using System;
using System.IO;
using System.Text;
using System.Linq;
using System.Diagnostics;
using System.Globalization;
using System.Collections.Generic;
using System.Reflection;
using System.Web.Script.Serialization;
using System.Windows.Forms;

static class Program {
    static readonly CultureInfo Inv=CultureInfo.InvariantCulture;
    static readonly string Root=AppDomain.CurrentDomain.BaseDirectory;
    static readonly string[] Fields={"J1_deg","J2_deg","J3_deg","J4_deg","J5_deg","X_mm","Y_mm","Z_mm"};
    static string Num(double? x){return x.HasValue && Segment.Finite(x.Value)?x.Value.ToString("0.######",Inv):"";}
    static string Values(IEnumerable<double> x){return string.Join("\t",x.Select(n=>Num(n)));}
    static StreamWriter Writer(string dir,string name){return new StreamWriter(Path.Combine(dir,name),false,new UTF8Encoding(true));}
    static string Label(string x){return "=+-@".IndexOf(x[0])<0?x:"'"+x;}
    static string Head(string prefix){
        return string.Join("\t",Fields.Take(5).Select(x=>prefix+x).Concat(
          new[]{"base","shoulder","elbow","wrist","grip"}.SelectMany(j=>new[]{"x","y","z"}.Select(k=>prefix+j+"_"+k+"_mm"))));
    }
    static void Export(string dest,List<Segment> runs,List<Trial> logs){
        using(var raw=Writer(dest,"measurements.tsv")){
            raw.WriteLine("file\tdevice_ms\tmode\tphase\t"+Head("")+"\t"+string.Join("\t",Fields.Take(5).Select(x=>"set_"+x)));
            foreach(var log in logs)foreach(var x in log.rows)
                raw.WriteLine(Label(log.file)+"\t"+x.ms+"\t"+x.mode+"\t"+x.phase+"\t"+Values(x.q.Concat(x.p))+"\t"+(x.u==null?"\t\t\t\t":Values(x.u)));
        }
        using(var metrics=Writer(dest,"metrics.tsv"))
        using(var pairs=Writer(dest,"trajectories.tsv")){
            metrics.WriteLine("run\tseries\tmode\tphase\tmodel\tcomplete\tduration_ms\tN\tpath_mm\tend_X\tend_Y\tend_Z\tend_error_mm\tRMSE_3D_mm\tSD_3D_mm\tpeak_3D_mm\t"+
                string.Join("\t",Fields.SelectMany(x=>new[]{"bias_","RMSE_","SD_"}.Select(n=>n+x)))+"\tnotes");
            pairs.WriteLine("run\tt_ms\tdevice_ms\tphase\t"+Head("arm_")+"\t"+Head("sim_")+"\t"+
                 string.Join("\t",Fields.Select(x=>"e_"+x))+"\tdistance_mm");
            foreach(var s in runs){
                var stats=Enumerable.Range(0,8).SelectMany(j=>Segment.Stats(s.Errors(j)));
                metrics.WriteLine(string.Join("\t",Label(s.id),s.src.series,s.mode,s.phase,s.kind,s.usable?"yes":"no",
                    s.Duration.ToString(),s.samples.Count.ToString(),Num(s.length),s.endpoint==null?"\t\t":Values(s.endpoint),
                    Num(s.endError),Num(s.rms3),Num(s.sd3),Num(s.peak),Values(stats),string.Join(" | ",s.notes).Replace("\t"," ")));
                bool jaw=!s.src.legacy && s.samples.Any(x=>!double.IsNaN(x.u[4]));
                for(int i=0;i<s.samples.Count;i++){
                    var row=s.samples[i];
                    pairs.Write(Label(s.id)+"\t"+(row.ms-s.samples[0].ms)+"\t"+row.ms+"\t"+row.phase+"\t"+Values(row.q.Concat(row.p)));
                    if(s.model.Count==0){pairs.WriteLine(new string('\t',29));continue;}
                    var e=row.Values().Zip(s.model[i],(x,y)=>x-y).ToArray();
                    if(!jaw)e[4]=double.NaN;
                    pairs.WriteLine("\t"+Values(s.model[i].Take(5).Concat(s.modelPoints[i]))+"\t"+Values(e)+"\t"+Num(Math.Sqrt(e.Skip(5).Sum(x=>x*x))));
                }
            }
        }
        var groups=runs.Where(s=>s.usable && !s.src.legacy && s.endpoint!=null && s.target!=null &&
              (s.phase=="play"||s.phase=="move")).GroupBy(s=>s.src.series+" · "+s.mode+" · "+s.phase+" · "+Values(s.src.cal));
        var repeat=groups.Select(g=>{
            var mean=Enumerable.Range(0,3).Select(i=>g.Average(s=>s.endpoint[i])).ToArray();
            int n=g.Count();
            return new {key=g.First().src.series+" · "+g.First().mode+" · "+g.First().phase,n,mean,
               scatter=n<2?(double?)null:Math.Sqrt(g.Sum(s=>Math.Pow(Segment.Dist(s.endpoint,mean),2))/(n-1)),
               bias=Segment.Dist(mean,g.First().target)};
        }).ToArray();
        using(var f=Writer(dest,"repeatability.tsv")){
            f.WriteLine("series\tn\tmean_x_mm\tmean_y_mm\tmean_z_mm\tspatial_SD_mm\tbias_to_B_mm");
            foreach(var g in repeat)f.WriteLine(g.key+"\t"+g.n+"\t"+Values(g.mean)+"\t"+Num(g.scatter)+"\t"+Num(g.bias));
        }
        string html;
        using(var f=new StreamReader(Assembly.GetExecutingAssembly().GetManifestResourceStream("Report.html")))html=f.ReadToEnd();
        var data=new JavaScriptSerializer{MaxJsonLength=int.MaxValue}.Serialize(new{runs=runs.Select(s=>s.Web()).ToArray(),repeat});
        File.WriteAllText(Path.Combine(dest,"report.html"),html.Replace("/*DATA*/",data.Replace("<","\\u003c")),new UTF8Encoding(false));
    }
    [STAThread] public static int Main(string[] args){
        bool batch=args.Length>=3 && args[0]=="--out";
        try{
            Application.EnableVisualStyles();
            string dest;
            if(batch){dest=Path.GetFullPath(args[1]);args=args.Skip(2).ToArray();}
            else{
                var dir=Path.Combine(Root,"experiments");
                if(args.Length==0)using(var dialog=new OpenFileDialog{
                    Title="Выберите один или несколько опытов с физической руки",
                    Multiselect=true,Filter="Опыты и журналы (*.txt)|*.txt",
                    InitialDirectory=Directory.Exists(dir)?dir:Root}){
                    if(dialog.ShowDialog()!=DialogResult.OK)return 0;
                    args=dialog.FileNames;
                }
                dest=Path.Combine(dir,"report_"+DateTime.Now.ToString("yyyyMMdd_HHmmss_fff"));
            }
            if(Directory.Exists(dest)&&Directory.EnumerateFileSystemEntries(dest).Any())
                throw new IOException("Папка отчёта уже занята");
            Plant.Start(Root);
            var logs=new List<Trial>();
            foreach(string path in args.Distinct(StringComparer.OrdinalIgnoreCase)){
                try{logs.Add(Trial.Read(path));}
                catch(Exception e){throw new InvalidDataException(Path.GetFileName(path)+" · "+e.Message);}
            }
            if(logs.Select(x=>x.file).Distinct(StringComparer.OrdinalIgnoreCase).Count()!=logs.Count)
                throw new InvalidDataException("Для сравнения возьмите файлы с разными именами");
            var runs=logs.SelectMany(Segment.Split).ToList();
            if(runs.Count==0)throw new InvalidDataException("Нет проходов хотя бы с двумя отсчётами");
            Directory.CreateDirectory(dest);
            Export(dest,runs,logs);
            if(!batch)Process.Start(new ProcessStartInfo(Path.Combine(dest,"report.html")){UseShellExecute=true});
            return 0;
        }catch(Exception e){
            if(batch)Console.Error.WriteLine(e);
            else MessageBox.Show(e.Message,"Анализ траекторий",MessageBoxButtons.OK,MessageBoxIcon.Warning);
            return 1;
        }finally{try{Plant.Shutdown();}catch(DllNotFoundException){}}
    }
}
