using System;
using System.IO;
using System.Linq;
using System.Collections.Generic;
using System.Globalization;

sealed class Segment {
    public Trial src;
    public string id,phase,mode,kind="none";
    public List<Sample> samples;
    public List<double[]> model=new List<double[]>();
    public List<double[]> modelPoints=new List<double[]>();
    public List<string> notes=new List<string>();
    public double[] endpoint;
    public double? endError, rms3, sd3, peak, length;
    public bool usable;
    public long Duration {get{return samples.Last().ms-samples[0].ms;}}
    public double[] target {get{return BenchPlan.Point(src.series,true);}}
    public static double Dist(double[] a,double[] b) {
        double d=0;for(int j=0;j<3;j++){double x=a[j]-b[j];d+=x*x;}return Math.Sqrt(d);
    }
    static bool Pause(Sample r){return r.phase=="paused"||r.phase=="guard";}
    static bool Motion(string s){return s=="play"||s=="move"||s=="record"||s=="start";}
    static double[] XYZ(Sample s){return s.p.Skip(12).ToArray();}
    public static IEnumerable<Segment> Split(Trial log){
        var rows=log.rows;
        bool still=!rows.Any(x=>Motion(x.phase));
        int number=0;
        for(int i=0;i<rows.Count;){
            var first=rows[i];
            if(!still&&!Motion(first.phase)){i++;continue;}
            int start=i++;
            while(i<rows.Count && first.mode==rows[i].mode &&
                  (rows[i].phase==first.phase || Pause(rows[i])))i++;
            int end=i;
            bool stop=i<rows.Count && rows[i].phase=="idle" && rows[i].mode==first.mode;
            // Phase changes after the controller tick. First idle is the arrival sample.
            if(stop)end++;
            if(end-start<2)continue;
            var run=new Segment{src=log,mode=first.mode,phase=first.phase,
                id=log.file+" · "+(++number),samples=rows.GetRange(start,end-start)};
            run.Evaluate(start,stop,still);
            yield return run;
        }
    }
    void Evaluate(int start,bool stop,bool still){
        notes.AddRange(src.warnings.Distinct().Take(5));
        bool gap=samples.Zip(samples.Skip(1),(a,b)=>b.ms-a.ms).Any(t=>t>src.Interval*1.6);
        if(gap)notes.Add("Пропуск по времени внутри прохода");
        if(still)notes.Add("Статическая запись. Оцените разброс и дрейф измерений.");
        else if(!stop)notes.Add("Нет перехода в idle после движения");
        if(start==0&&!still)notes.Add("Запись началась на ходу, начало не подтверждено");
        if(samples.All(x=>x.Valid)&&!gap)length=samples.Zip(samples.Skip(1),(a,b)=>Dist(XYZ(a),XYZ(b))).Sum();
        usable=notes.Count==0 && !still;
        string ack;
        if(!src.legacy && (phase=="move" || phase=="play") &&
           (!src.arrivals.TryGetValue(start+samples.Count-1,out ack) || ack!=phase)){
            notes.Add("Нет подтверждения завершения движения от платы");usable=false;
        }
        if(stop&&!still){
            long t=samples.Last().ms;
            var tail=src.rows.Skip(start+samples.Count-1).TakeWhile(r=>r.phase=="idle" && r.ms<=t+500).ToArray();
            if(tail.Length>0 && tail.Last().ms-t>=500-src.Interval && tail.All(x=>x.Valid) &&
               tail.Zip(tail.Skip(1),(x,y)=>y.ms-x.ms).All(dt=>dt<=src.Interval*1.6)){
                var window=tail.Where(r=>r.ms>=t+200).ToArray();
                if(window.Length>=2)endpoint=Enumerable.Range(12,3).Select(j=>window.Average(x=>x.p[j])).ToArray();
            }
            if(endpoint==null)notes.Add("Нет полного окна 0,2–0,5 с после перехода в idle");
        }
        if(target!=null && phase!="start" && !still){
            var a=BenchPlan.Point(src.series,false);
            if(!samples[0].Valid || Dist(a,XYZ(samples[0]))>20) {
                notes.Add("Начало дальше 20 мм от A. Проверьте номер серии и направление.");usable=false;
            }
            if(endpoint!=null && usable)endError=Dist(endpoint,target);
        }
        if(phase=="record")notes.Add("Ручная демонстрация. Для оценки воспроизведения выберите проход play.");
        if(phase!="move"&&phase!="play")return;
        if(src.legacy && (mode!="ik" || target==null || !usable)){
            notes.Add("Старый журнал без заданий регулятора. Показаны только измерения.");return;
        }
        if(!usable || samples.Any(x=>!x.Valid || Pause(x)))return;
        if(!src.legacy && !samples.Any(s=>s.u.Take(4).Any(x=>!double.IsNaN(x))))return;
        Simulate();
    }
    void Simulate(){
        double[] q=(double[])samples[0].q.Clone();
        if(double.IsNaN(q[4]))q[4]=0; // J5 has no contribution to linkPositions.
        double[] demand=(double[])q.Clone();
        if(src.legacy){
            if(Plant.IK(target,q,demand)!=0){notes.Add("B недоступна с калибровкой модели");return;}
            kind="scenario";
            notes.Add("Реконструкция по точке B из плана. Команды и момент их выдачи не записаны. Это оценка сценария.");
        } else {
            kind="sync";
        }
        Plant.ResetRun(q);
        var xyz=new double[3];
        int contacts=0;long steps=0;
        for(int i=0;i<samples.Count;i++){
            var row=samples[i];
            if(i>0) {
                // Use the previous command during [t(i-1),t(i)). Round cumulative time only.
                if(!src.legacy){
                    var u=samples[i-1].u;
                    for(int j=0;j<5;j++)if(!double.IsNaN(u[j]))demand[j]=u[j];
                }
                long next=(row.ms-samples[0].ms+1)/2;
                contacts+=Plant.AdvanceRun(demand,q,xyz,(int)(next-steps),src.legacy?0:1)>0?1:0;
                steps=next;
            }
            if(q.Any(x=>!Finite(x)))throw new InvalidDataException("MuJoCo вернул недостоверное состояние");
            var p=Plant.Points(q,src.cal);modelPoints.Add(p);
            model.Add(q.Concat(p.Skip(12)).ToArray());
        }
        if(contacts>0){notes.Add("В симуляции обнаружен контакт со столом. Проверьте геометрию.");usable=false;}
        // t=0 is the imposed initial condition, excluded from every error statistic.
        var errors=samples.Skip(1).Select((s,k)=>Dist(XYZ(s),model[k+1].Skip(5).ToArray())).ToArray();
        rms3=Math.Sqrt(errors.Average(x=>x*x)); peak=errors.Max();
        if(errors.Length>1)sd3=Math.Sqrt(Enumerable.Range(5,3).Sum(j=>Math.Pow(Stats(Errors(j))[2],2)));
    }
    public static bool Finite(double x){return !double.IsNaN(x)&&!double.IsInfinity(x);}
    public static double? Safe(double x){return Finite(x)?(double?)x:null;}
    public static double?[] Clean(IEnumerable<double> x){return x.Select(Safe).ToArray();}
    public static double[] Stats(double[] e){
        if(e.Length==0)return new double[]{double.NaN,double.NaN,double.NaN};
        double bias=e.Average();
        return new[]{bias,Math.Sqrt(e.Average(x=>x*x)),e.Length<2?double.NaN:Math.Sqrt(e.Sum(x=>(x-bias)*(x-bias))/(e.Length-1))};
    }
    public double[] Errors(int j){
        if(model.Count==0 || (j==4 && !samples.Any(s=>s.u!=null && !double.IsNaN(s.u[4]))))return new double[0];
        return samples.Skip(1).Select((s,k)=>s.Values()[j]-model[k+1][j]).Where(Finite).ToArray();
    }
    public object Web(){
        return new {id,mode,phase,kind,notes,usable,endpoint,endError,peak,rms3,sd3,length,
            series=src.series,legacy=src.legacy,A=BenchPlan.Point(src.series,false),B=target,
            t=samples.Select(s=>s.ms-samples[0].ms).ToArray(),
            arm=samples.Select(s=>Clean(s.Values())).ToArray(),sim=model.Select(Clean).ToArray(),
            goal=samples.Select(s=>s.u==null?null:Clean(s.u)).ToArray(),
            stats=Enumerable.Range(0,8).Select(j=>Clean(Stats(Errors(j)))).ToArray()};
    }
}
