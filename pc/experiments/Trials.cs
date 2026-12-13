using System;
using System.IO;
using System.Linq;
using System.Text;
using System.Collections.Generic;
using System.Globalization;
using System.Runtime.InteropServices;

// Independent offline process. No serial port or commands to a live manipulator.
static class Plant {
    [DllImport("kernel32",CharSet=CharSet.Unicode,SetLastError=true)]
    static extern IntPtr LoadLibraryEx(string path,IntPtr handle,uint flags);
    [DllImport("ArmPhysics.dll")] static extern int Init(byte[] xml,StringBuilder error,int size);
    [DllImport("ArmPhysics.dll")] public static extern void Shutdown();
    [DllImport("ArmPhysics.dll")] public static extern void ResetRun(double[] q);
    [DllImport("ArmPhysics.dll")] public static extern int AdvanceRun(double[] q,[Out] double[] state,[Out] double[] xyz,int steps,int profiled);
    [DllImport("ArmPhysics.dll")] public static extern int IK(double[] xyz,double[] current,[In,Out] double[] q);
    [DllImport("ArmPhysics.dll")] static extern void CalibratedFK(double[] q,double[] calibration,[Out] double[] points);
    [DllImport("ArmPhysics.dll")] static extern void FK(double[] q,[Out] double[] points);
    public static double[] Points(double[] q,double[] cal) {
        var p=new double[15];
        if(q.Take(4).Any(double.IsNaN))return Enumerable.Repeat(double.NaN,15).ToArray();
        if(cal==null)FK(q,p);else CalibratedFK(q,cal,p);
        return p;
    }
    public static void Start(string root) {
        var dir=Path.Combine(root,"pc","simulator");
        foreach(string dll in new[]{"mujoco.dll","ArmPhysics.dll"})
            if(LoadLibraryEx(Path.Combine(dir,dll),IntPtr.Zero,0x900)==IntPtr.Zero)
                throw new IOException("Не удалось загрузить "+dll+" из "+dir);
        var xml=File.ReadAllBytes(Path.Combine(dir,"Arm.xml")); Array.Resize(ref xml,xml.Length+1);
        var error=new StringBuilder(1024);
        if(Init(xml,error,error.Capacity)!=337)throw new IOException("MuJoCo · "+error);
    }
}

sealed class Sample {
    public long ms;
    public string mode,phase;
    public double[] q,p,u;
    public double[] Values() { return q.Concat(p.Skip(12)).ToArray(); }
    public bool Valid {get{return !q.Take(4).Concat(p.Skip(12)).Any(double.IsNaN);}}
}

sealed class Trial {
    public string file,series;
    public bool legacy,complete;
    public double[] cal;
    public readonly List<Sample> rows=new List<Sample>();
    public readonly List<string> warnings=new List<string>();
    // Board acknowledgements precede the first idle sample, and belong to that transition only.
    public readonly Dictionary<int,string> arrivals=new Dictionary<int,string>();
    public int Interval {get{return legacy?100:20;}}
    public static double Number(string s) {
        if(s=="")return double.NaN;
        double v;
        if(!double.TryParse(s,NumberStyles.Float,CultureInfo.InvariantCulture,out v) ||
           double.IsNaN(v)||double.IsInfinity(v)||Math.Abs(v)>100000)
            throw new InvalidDataException("Недопустимое число в данных");
        return v;
    }
    static double[] ReadFields(string[] f,int at,int n) {
        return f.Skip(at).Take(n).Select(Number).ToArray();
    }
    public static Trial Read(string path) {
        var log=new Trial{file=Path.GetFileName(path),series="FREE"};
        int lineNo=0;
        string session=null;
        foreach(string s in File.ReadLines(path)) {
            ++lineNo;
            if(lineNo==1) {
                if(s.StartsWith("# ARM1 ")) {log.series=s.Substring(7).Trim(); continue;}
                if(!s.StartsWith("session\tdevice_ms\tmode\tphase\tJ1_deg\t")||s.Split('\t').Length!=24)
                    throw new InvalidDataException("Нужен файл опыта .arm.txt или журнал физической руки с 24 столбцами");
                log.legacy=true;
                var key=Path.GetFileNameWithoutExtension(path).Split('_')[0].ToUpperInvariant();
                if(BenchPlan.Point(key,true)!=null)log.series=key;
                continue;
            }
            if(string.IsNullOrWhiteSpace(s))continue;
            var a=new Sample();
            var f=s.Split(log.legacy?'\t':',');
            if(log.legacy) {
                if(f.Length!=24)throw new InvalidDataException("Неполная строка "+lineNo);
                if(session!=null && session!=f[0])throw new InvalidDataException("Разные сеансы платы в одном файле");
                session=f[0];
                a.q=ReadFields(f,4,5);a.p=ReadFields(f,9,15);
            } else {
                if(f[0]=="REF"){
                    if(f.Length!=10 || log.cal!=null || log.rows.Count!=0)throw new InvalidDataException("Изменилась привязка FK");
                    log.cal=ReadFields(f,1,9);
                    if(log.cal.Any(double.IsNaN) || log.cal.Skip(4).Take(4).Any(v=>Math.Abs(v)!=1) ||
                       (log.cal[8]!=0 && log.cal[8]!=1))throw new InvalidDataException("Некорректная калибровка");
                    continue;
                }
                if(f[0]!="EXP") {
                    if(s=="# end complete")log.complete=true;
                    if(s.StartsWith("ERR ")||s.StartsWith("WATCH ")||s.StartsWith("FAULT ")||s.StartsWith("WARN "))
                        log.warnings.Add(s);
                    if(s.StartsWith("OK reached"))log.arrivals[log.rows.Count]="move";
                    if(s.StartsWith("OK playback complete"))log.arrivals[log.rows.Count]="play";
                    continue;
                }
                if(log.cal==null || f.Length!=15)throw new InvalidDataException("Проверьте REF и строку "+lineNo);
                a.q=ReadFields(f,5,5);a.u=ReadFields(f,10,5);
                int mask;
                if(!int.TryParse(f[4],out mask)||mask<0||mask>31)throw new InvalidDataException("Маска приводов");
                for(int j=0;j<5;j++) {
                    if(((mask&(1<<j))!=0)==double.IsNaN(a.u[j]))throw new InvalidDataException("Состав заданий в строке "+lineNo);
                    if(!double.IsNaN(a.u[j]) && (j==0?!BaseLimits.Allows(a.u[j]):a.u[j]<0 || a.u[j]>90))
                        throw new InvalidDataException("Задание за пределами J"+(j+1));
                }
                a.p=Plant.Points(a.q,log.cal);
            }
            long t;
            if(!long.TryParse(f[1],out t)||t<0 || t>uint.MaxValue)throw new InvalidDataException("Метка времени");
            if(log.rows.Count!=0 && log.rows.Last().ms>=t)
                throw new InvalidDataException("Время не возрастает, строка "+lineNo);
            a.ms=t;a.mode=f[2];a.phase=f[3];log.rows.Add(a);
        }
        if(log.rows.Count<2)throw new InvalidDataException("Недостаточно отсчётов");
        if(!log.legacy && !log.complete)log.warnings.Add("Нет подтверждения завершения записи");
        int bad=log.rows.Count(x=>!x.Valid);
        if(bad>0)log.warnings.Add("Нет данных J1–J4 или XYZ в "+bad+" строках. Пропуски не заменяются нулями.");
        if(log.rows.Any(x=>x.phase=="paused"||x.phase=="guard"))log.warnings.Add("Была пауза обратной связи или проверка J1");
        return log;
    }
}
