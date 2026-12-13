using System;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Collections.Generic;
using System.Windows.Forms;

// Build.ps1 -Test. The serial transport is a list of strings, never a COM device.
static class BenchTests {
    static int checks;
    static void Check(bool yes,string msg){if(!yes)throw new Exception(msg);checks++;}
    const string Reference="REF,160,90,90,90,1,1,1,1,1";
    static string Frame(int ms,string phase,int q,int goal) {
        return "EXP,"+ms+",joy,"+phase+",1,"+q+",90,90,90,90,"+goal+",,,,";
    }
    static string[] Loop(int shift) {
        return new[]{"# ARM1 FREE",Reference,Frame(100,"idle",160,160),Frame(120,"move",160,161),
            Frame(140,"move",160+shift,162),Frame(160,"move",161+shift,163),"OK reached",
            Frame(180,"idle",163,163),"# end complete"};
    }
    static void LogTests(string dir) {
        string path=Path.Combine(dir,"case.arm.txt");
        Func<string[],Segment> read=lines=>{File.WriteAllLines(path,lines);return Segment.Split(Trial.Read(path)).First();};
        var a=read(Loop(0));var b=read(Loop(2));
        Check(a.usable && a.kind=="sync" && a.Duration==60 && a.model.Count==4,"controller timeline");
        Check(a.model[0][0]==160 && a.model[1][0]>160,"reset and advance");
        Check(a.model.Zip(b.model,(x,y)=>x.SequenceEqual(y)).All(x=>x),"measured q fed back to model");
        Check(a.Errors(0).Length==3 && a.Errors(4).Length==0,"initial state or inactive gripper counted");
        Check(!read(Loop(0).Where(x=>x!="OK reached").ToArray()).usable,"abort");
        Check(!read(Loop(0).Where(x=>!x.StartsWith("EXP,140")).ToArray()).usable,"gap");
        Check(!read(Loop(0).Select(x=>x.Replace("140,joy,move","140,joy,paused")).ToArray()).usable,"pause");
        Check(!read(Loop(0).Select(x=>x.Replace("140,joy,move,1,160","140,joy,move,1,")).ToArray()).usable,"sensor gap");
        Check(!read(Loop(0).Take(8).ToArray()).usable,"unconfirmed close");
        bool caught=false;
        try{read(Loop(0).Select(x=>x.Replace("EXP,140","EXP,120")).ToArray());}catch(InvalidDataException){caught=true;}
        Check(caught,"duplicate timestamp");
        var st=Segment.Stats(new[]{1.0,2,3});
        Check(st[0]==2 && st[2]==1 && Math.Abs(st[1]-Math.Sqrt(14.0/3))<1e-8,"bias RMSE sample SD");
        Check(Segment.Dist(new double[]{0,0,0},new double[]{3,4,0})==5,"vector distance");
        Check(Math.Abs(Plant.Points(new double[]{160,90,90,90,0},new double[]{160,90,90,90,1,1,1,1,1})[14]-330)<.01,"FK calibration");
        var multi=Loop(0).Take(8).Concat(Loop(0).Skip(3).Where(x=>x!="OK reached")
            .Select(x=>x.Replace("120,","220,").Replace("140,","240,").Replace("160,joy","260,joy").Replace("180,","280,"))).ToArray();
        File.WriteAllLines(path,multi);
        var parts=Segment.Split(Trial.Read(path)).ToList();
        Check(parts.Count==2 && parts[0].usable && !parts[1].usable,"ack applied to wrong motion");
    }
    static void ControlTests(string dir){
        var sent=new List<string>();
        var flags=BindingFlags.Instance|BindingFlags.NonPublic;
        using(var rec=new Recorder(Path.Combine(dir,"standard.txt"),sent.Add)){
            Action<string,object> call=(name,arg)=>typeof(Recorder).GetMethod(name,flags).Invoke(rec,new[]{arg});
            Action<string> send=s=>call("Send",s),line=s=>call("HandleLine",s);
            call("SetConnected",true);line("OK mode ik");
            var list=(ComboBox)typeof(Recorder).GetField("series",flags).GetValue(rec); list.SelectedItem="IK02";
            typeof(Recorder).GetMethod("FillPoint",flags).Invoke(rec,new object[]{true});
            var fields=(NumericUpDown[])typeof(Recorder).GetField("ikFields",flags).GetValue(rec);
            Check(fields[0].Value==108 && fields[1].Value==127 && fields[2].Value==75 && sent.Count==0,"prefill must not send");
            send("log exp");line("OK log exp");line(Reference);line(Frame(100,"idle",160,160));line(Frame(120,"idle",160,160));
            send("log off");line("OK log off");
            var archive=Directory.GetFiles(Path.Combine(dir,"experiments"),"*.arm.txt").Single();
            Check(Trial.Read(archive).complete && Trial.Read(archive).series=="IK02","archive not saved");
            line("OK mode teach");list.SelectedItem="TEACH";
            Check(list.Text=="TEACH" && BenchPlan.Point("TEACH",false).SequenceEqual(BenchPlan.Point("IK02",false))
                && BenchPlan.Point("TEACH",true).SequenceEqual(BenchPlan.Point("IK02",true)),"TEACH route");
            send("log exp");line("OK log exp");line(Reference);
            line(Frame(100,"record",160,160).Replace(",joy,",",teach,"));
            line(Frame(120,"record",160,160).Replace(",joy,",",teach,"));
            send("log off");line("OK log off");
            var demo=Directory.GetFiles(Path.Combine(dir,"experiments"),"TEACH_teach_*.arm.txt").Single();
            Check(Trial.Read(demo).series=="TEACH" && Trial.Read(demo).complete,"TEACH archive");
            line("OK mode ik");
            Check(!File.Exists(Path.Combine(dir,"standard.txt")),"legacy TXT overwritten");
            send("log on");line("OK log on");line("DATA,200,ik,idle,160,90,90,90,0,0,0,0,0,0,50,0,0,135,0,0,220,0,0,330");
            send("log off");line("OK log off");
            Check(File.ReadAllLines(Path.Combine(dir,"standard.txt")).Length==2,"regular log");
            send("log exp");line("ERR set reference: test");send("log on");line("OK log on");send("log off");line("OK log off");
            Check(File.ReadAllLines(Path.Combine(dir,"standard.txt")).Length==1,"capture recovery");
        }
    }
    [STAThread] public static int Main(string[] args){
        try {
            Plant.Start(args[0]);LogTests(args[1]);ControlTests(args[1]);Console.WriteLine("PASS "+checks+" experiment checks");return 0;
        }catch(Exception e){Console.Error.WriteLine(e);return 1;}finally{Plant.Shutdown();}
    }
}
