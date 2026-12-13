using System;
using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Reflection;
using System.Collections.Generic;

// No serial devices are opened. Sample lines from the Mega firmware host harness.
static class Regression {
    static readonly double[] goal={166.9,87.2,47.3,45,0};
    static readonly List<string> writes=new List<string>();
    static long now;
    static Transfer t;
    static int checks;
    static void Check(bool ok,string name){
        if(!ok)throw new Exception(name+(t==null?"":" / "+t.Message));
        ++checks;
    }
    static void AtStart(){
        t.Line("deg J1=160.0 J2=90.0 J3=90.0 J4=90.0 J5=87.1");
        t.Line("raw J1=1800 J2=760 J3=800 J4=820 J5=309");
        t.Line("FK mm X=5.5 Y=0.0 Z=329.9 dX=5.5 dY=0.0 dZ=-0.1");
    }
    static void AtGoal(){
        t.Line("deg J1=166.9 J2=87.2 J3=47.2 J4=45.1 J5=87.1");
        t.Line("FK mm X=176.0 Y=22.3 Z=189.9 dX=170.5 dY=22.2 dZ=-140.0");
    }
    static void Ready(){
        now=0;writes.Clear();t=new Transfer(writes.Add,()=>now);
        t.Prepare(goal,true);Check(writes.Count==0,"offline");
        t.Connect();now=2000;t.Tick();
        t.Line("OK serial 115200; end commands with Enter or ';'; type help");
        AtStart();Check(writes.Count==2 && writes[0]=="?\n" && writes[1]=="pos\n" && t.Ready,"probe");
        writes.Clear();
    }
    static void Ask(bool grip){
        Ready();t.Prepare(goal,grip);AtStart();
        Check(t.Confirming && writes.Count==1 && writes[0]=="pos\n","confirmation required");
    }
    static void Send(bool grip){
        Ask(grip);t.Confirm();AtStart();
        Check(t.Running && writes.Count==3 && writes[2]=="goto 1 166.9;goto 2 87.2;goto 3 47.3;goto 4 45.0;","packet");
    }
    static void Acks(){
        t.Line("OK target J1=166.9 J2=90.0 J3=90.0 J4=90.0 J5=87.1");
        t.Line("OK reached");
        Check(writes.Count==3,"early reached");
        t.Line("OK target J1=166.9 J2=87.2 J3=90.0 J4=90.0 J5=87.1");
        t.Line("OK target J1=166.9 J2=87.2 J3=47.3 J4=90.0 J5=87.1");
        t.Line("OK target J1=166.9 J2=87.2 J3=47.3 J4=45.0 J5=87.1");
        t.Line("OK reached");
        Check(writes.Count==4 && writes[3]=="pos\n","verify first");
    }
    static void ElbowEdge(){
        t.Line("deg J1=160.0 J2=89.7 J3=-2.3 J4=1.3 J5=85.8");
        t.Line("raw J1=1800 J2=758 J3=200 J4=224 J5=313");
        t.Line("FK mm X=82.1 Y=0.4 Z=19.9 dX=82.1 dY=0.4 dZ=-310.1");
    }
    static void TestZeroMargin(){
        double[] target={150,0,0,0,0};
        Check(Arm.Legal(target,false),"J1 below start angle");
        for(int i=1;i<5;i++){
            var sample=(double[])target.Clone();
            sample[i]=-10;
            Check(Arm.Legal(sample,true) && Arm.Reached(sample,target),"lower edge J"+(i+1));
            Check(sample[i]==-10 && !Arm.Legal(sample,false),"keep signed feedback only");
            sample[i]=-10.1;
            Check(!Arm.Legal(sample,true) && !Arm.Reached(sample,target),"below edge J"+(i+1));
            sample[i]=-.1;
            Check(!Arm.Legal(sample,false),"no negative goals");
            if(i<4){
                target[i]=5;
                Check(!Arm.Reached(sample,target),"positive goal still requires motion");
                target[i]=0;
            }
        }
        target[0]=0;
        Check(!Arm.Legal(target,true),"J1 remains absolute");
    }
    static void TestElbow(){
        double[] end={160,90,0,0,90};
        double[] actual={160,89.7,-2.3,1.3,85.8};
        Check(Arm.Reached(actual,end) && actual[2]==-2.3,"lower margin");
        Check(!Arm.Near(actual,end,1,2),"raw drift still checked");
        Ready();t.Refresh();
        t.Line("deg J1=160.0 J2=89.7 J3=-1.2 J4=1.3 J5=85.8");
        t.Line("FK mm X=84.2 Y=0.4 Z=21.5 dX=0 dY=0 dZ=0");
        Check(t.Ready && t.Measured[2]==-1.2,"A2 raw 207");
        t.Prepare(end,true);ElbowEdge();
        Check(t.Confirming && !t.JawOnly && writes.Count==2,"19.9 mm starting pose permits transfer");
        t.Cancel();
        foreach(int jaw in new[]{0,90}){
            Ready();t.PrepareJaw(jaw);ElbowEdge();
            Check(t.Confirming && t.JawOnly && writes.Count==1,"jaw-only confirmation");
            t.Confirm();ElbowEdge();
            Check(writes.Count==3 && writes[0]=="pos\n" && writes[1]=="pos\n" &&
                  writes[2]==(jaw==0?"grip open\n":"grip close\n"),"no goto in jaw-only mode");
            t.Line("OK reached");Check(writes.Count==4 && writes[3]=="diag\n","require D11 report");
            t.Line("J3 A2 raw=200.00 deg=-2.3 raw0=215 raw90=800 LOWER_MARGIN");
            t.Line(jaw==0?"J5 D11=500us target_deg=0.0":"J5 D11=2500us target_deg=90.0");
            Check(t.Ready && t.Message.Contains("D11="),"show actual D11 setting");
        }
        Ready();t.PrepareJaw(0);ElbowEdge();t.Cancel();t.Confirm();
        Check(t.Ready && writes.Count==1,"jaw-only cancelled");
        Ready();t.PrepareJaw(0);ElbowEdge();t.Confirm();ElbowEdge();
        t.Line("OK target J5 already requested");t.Line("J5 D11=OFF");
        Check(t.Failed && writes.Count==4 && t.Message.Contains("OFF"),"D11 off not reported as success");
        foreach(int jaw in new[]{0,90}){
            Ready();t.PrepareJaw(jaw);ElbowEdge();t.Confirm();ElbowEdge();t.Line("OK reached");
            t.Line(jaw==0?"J5 D11=600us target_deg=0.0":"J5 D11=2400us target_deg=90.0");
            Check(t.Failed && writes.Count==4,"old firmware pulse must not pass");
        }
        Ready();t.PrepareJaw(90);ElbowEdge();t.Confirm();
        t.Line("ERR feedback/limit J3 A2 raw=149.00 deg=-10.2 OUT_OF_RANGE");
        Check(t.Failed && writes.Count==2,"no jaw command on feedback error");
    }
    static void TestTableClearance(){
        // Both reported transfers start with the jaws below the former 20 mm cutoff.
        foreach(bool lift in new[]{false,true}){
            double[] target={166.9,90,0,lift?45.2:0,90};
            Action feedback=()=>{
                t.Line(lift?"deg J1=166.9 J2=87.4 J3=-2.5 J4=15.0 J5=91.3":
                            "deg J1=166.9 J2=87.4 J3=-2.3 J4=14.3 J5=91.6");
                t.Line(lift?"FK mm X=105.7 Y=13.3 Z=17.2":"FK mm X=104.8 Y=13.2 Z=17.4");
            };
            Ready();t.Prepare(target,false);feedback();
            Check(t.Confirming && writes.Count==1,"low pickup requires confirmation");
            t.Confirm();feedback();
            Check(t.Running && writes.Count==3 && writes[2]=="goto 1 166.9;goto 2 90.0;goto 3 0.0;goto 4 "+
                  (lift?"45.2;":"0.0;"),"low pickup command preserves grip");
            string startJ3=lift?"-2.5":"-2.3", startJ4=lift?"15.0":"14.3", endJ4=lift?"45.2":"0.0";
            t.Line("OK target J1=166.9 J2=87.4 J3="+startJ3+" J4="+startJ4+" J5=91.3");
            t.Line("OK target J1=166.9 J2=90.0 J3="+startJ3+" J4="+startJ4+" J5=91.3");
            t.Line("OK target J1=166.9 J2=90.0 J3=0.0 J4="+startJ4+" J5=91.3");
            t.Line("OK target J1=166.9 J2=90.0 J3=0.0 J4="+endJ4+" J5=91.3");
            t.Line("OK reached");
            t.Line("deg J1=166.9 J2=90.0 J3=0.0 J4="+endJ4+" J5=91.3");
            t.Line(lift?"FK mm X=161.7 Y=20.3 Z=54.5":"FK mm X=83.6 Y=10.5 Z=23.8");
            Check(t.Ready && writes.Count==4 && writes[3]=="pos\n","low transfer verified");
        }
        double[] low={160,75,0,0,0}, far={160,60,0,85,90}, touch={160,73,0,0,0};
        Check(Arm.Clearance(low)==null && Arm.Clearance(far)==null,"free low poses");
        Check(Arm.Points(touch)[14]>0 && Arm.Clearance(touch)=="Контакт со столом","jaw corner hits before TCP");
        Check(Arm.CheckPath(low,far)=="Контакт со столом","blocked between free endpoints");
        Check(Arm.Clearance(new double[]{160,85,-10,-10,0}).Contains("основанию"),"base guard remains active");
    }
    static void TestBaseTurn(){
        foreach(double angle in new[]{75,106.2,109.9,111.9,232.1,234,238.3,250}){
            double[] outside={angle,87.2,47.3,45,90};
            Ready();t.Prepare(outside,false,true);
            Check(t.Ready && writes.Count==0,"no transfer outside cable limits");
            var p=Arm.Points(outside);
            Check(Arm.IK(new[]{p[12],p[13],p[14]},Arm.Home,new double[5])!=0,"IK rejects outside J1");
        }
        foreach(double angle in new[]{112,232}){
            double[] edge={angle,87.2,47.3,45,90};
            var p=Arm.Points(edge);var q=new double[5];
            Check(Arm.IK(new[]{p[12],p[13],p[14]},Arm.Home,q)==0 && Math.Abs(q[0]-angle)<.01,"IK at cable limit");
        }
        double[] target={232,90,90,90,90};
        Action start=()=>{
            t.Line("deg J1=160.1 J2=89.7 J3=90.2 J4=89.6 J5=87.4");
            t.Line("FK mm X=6.9 Y=0.0 Z=329.9");
        };
        Ready();t.Prepare(target,false,true);start();start();
        Check(t.Running && writes.Count==3 && writes[2]=="goto 1 232.0;goto 2 90.0;goto 3 90.0;goto 4 90.0;","J1 to 232");
        t.Line("OK target J1=232.0 J2=89.7 J3=90.2 J4=89.6 J5=87.4");
        t.Line("OK target J1=232.0 J2=90.0 J3=90.2 J4=89.6 J5=87.4");
        t.Line("OK target J1=232.0 J2=90.0 J3=90.0 J4=89.6 J5=87.4");
        t.Line("OK target J1=232.0 J2=90.0 J3=90.0 J4=90.0 J5=87.4");
        t.Line("OK reached");
        t.Line("deg J1=232.1 J2=90.0 J3=90.0 J4=90.0 J5=87.4");
        t.Line("FK mm X=1.7 Y=5.2 Z=329.9");
        Check(t.Ready && writes.Count==4 && t.Measured[0]==232.1,"J1 sensor above nominal upper endpoint");
        foreach(double angle in new[]{107.0,109.9,111.9,232.1,234.0,235.0,237.0}){
            double[] sample={angle,90,90,90,90};
            Check(Arm.Legal(sample,true) && !Arm.Legal(sample,false),"base margin is sensor-only");
            Check(Arm.CheckPath(sample,Arm.Home)==null,"can return from base margin");
        }
        Check(!Arm.Reached(new double[]{233,90,90,90,90},target),"arrival tolerance unchanged");
        Check(!Arm.Legal(new double[]{237.1,90,90,90,90},true) &&
              !Arm.Legal(new double[]{106.9,90,90,90,90},true),"AS5600 hard limits");
        Ready();t.Prepare(target,false,true);start();start();
        t.Line("WATCH J1 wrong direction delta_deg=-3.5 elapsed_ms=60 from=160.1 at=156.6 target=232.0");
        t.Line("ERR no commanded motion J1");t.Line("OK reached");AtStart();
        Check(t.Failed && t.Message.Contains("at=156.6") && writes.Count==3,"J1 fault details and no retry");
        Ready();t.Prepare(target,false,true);start();start();
        t.Line("WATCH J1 unstable feedback delta_deg=-1.7 elapsed_ms=140 from=221.8 at=220.1 target=232.0 steps=3");
        t.Line("ERR no commanded motion J1");t.Line("OK reached");AtStart();
        Check(t.Failed && t.Message.Contains("steps=3") && writes.Count==3,"J1 verification timeout and no retry");
    }
    static void TestTransfer(){
        Send(false);Acks();AtGoal();Check(t.Ready && writes.Count==4,"preserve J5");
        Send(true);Acks();AtGoal();Check(writes.Count==5 && writes[4]=="grip open\n","explicit J5");
        t.Line("OK target J5 open");t.Line("OK reached");t.Line("J5 D11=500us target_deg=0.0");Check(t.Ready,"jaw done");
        Ask(true);t.Cancel();t.Confirm();Check(t.Ready && writes.Count==1,"cancelled");
        Ask(false);now+=30001;t.Confirm();Check(t.Ready && writes.Count==1,"expired");
        Ask(false);t.Confirm();AtGoal();Check(writes.Count==2 && t.Ready,"arm moved");
        Send(true);t.Stop();t.Line("OK stopped");AcksIgnored();Check(writes[3]=="stop\n" && writes.Count==4 && t.Ready,"stop");
        Send(true);t.Line("FAULT J2 neutral");AcksIgnored();Check(t.Failed && writes.Count==3,"hold lost");
        Send(true);now+=16000;t.Tick();AcksIgnored();Check(t.Failed && writes.Count==3,"no retry");
        Send(true);Acks();AtStart();Check(t.Failed && writes.Count==4,"wrong feedback");
        Ask(true);t.Confirm();t.Line("Mega arm ready | modes-21 | JOY");AtStart();Check(t.Failed && writes.Count==2,"reset");
        Ready();t.Prepare(new double[]{160,90,double.NaN,90,90},true);Check(writes.Count==0,"NaN");
        Ready();t.Prepare(new double[]{160,90,91,90,90},false);Check(writes.Count==0,"range");
        Ready();t.Prepare(new double[]{160,0,0,90,90},false);AtStart();Check(!t.Confirming && writes.Count==1,"table");
        Ready();t.Prepare(goal,false);t.Line("deg J1=160.0 J2=90.0 J3=90.0 J4=90.0 J5=87.1");
        t.Line("FK mm X=50.0 Y=0.0 Z=330.0");Check(t.Failed && writes.Count==1,"calibration mismatch");
    }
    static void AcksIgnored(){t.Line("OK reached");AtGoal();}
    static void TestDirectTransfer(){
        Ready();t.Prepare(goal,true,true);AtStart();
        Check(!t.Confirming && writes.Count==2 && writes[1]=="pos\n","direct transfer still rechecks");
        AtStart();Check(writes.Count==3 && t.Running,"direct move only after second sample");
        Acks();AtGoal();Check(writes.Count==5 && writes[4]=="grip open\n","direct with explicit J5");
        t.Line("OK reached");t.Line("J5 D11=500us target_deg=0.0");
        t.PrepareJaw(90);AtStart();
        Check(t.Confirming && t.JawOnly && writes.Count==7,"J5 keeps a separate dialog");
        Ready();t.Prepare(goal,false,true);AtStart();AtGoal();
        Check(t.Ready && writes.Count==2,"drift blocks direct transfer");
        Ready();t.Prepare(new double[]{160,0,0,90,90},false,true);AtStart();
        Check(t.Ready && writes.Count==1,"collision blocks direct transfer");
        Ready();t.Prepare(goal,false,true);AtStart();t.Stop();AtStart();
        Check(writes.Count==3 && writes[2]=="stop\n","stop during direct recheck");
        Ready();t.Prepare(goal,false,true);AtStart();now+=3000;t.Tick();AtStart();
        Check(t.Failed && writes.Count==2,"direct recheck timeout");
    }
    static void TestModel(){
        var q=new double[5];var xyz=new double[3];
        Check(Arm.IK(new double[]{176,22,190},Arm.Home,q)==0 && Arm.Near(q,goal,.05,.05),"shared IK");
        Check(Arm.IK(new double[]{0,0,0},Arm.Home,q)!=0,"unreachable");
        var rng=new Random(14);int valid=0;
        for(int i=0;i<80;i++){
            double[] target={112+120*rng.NextDouble(),65+25*rng.NextDouble(),45+45*rng.NextDouble(),45+45*rng.NextDouble(),(i%2)*90};
            if(Arm.Clearance(target)!=null)continue;
            for(int j=0;j<260;j++)Arm.Step(target,q,xyz);
            Check(Arm.Near(q,target,.02,.02) && Math.Abs(q[4]-target[4])<.05,"convergence");
            var p=Arm.Points(q);
            for(int k=0;k<3;k++) Check(Math.Abs(p[12+k]-xyz[k])<.002,"MuJoCo / FK");
            valid++;
        }
        Check(valid>60,"sample count");
    }
    static void TestBaseApproach(){
        var q=new double[5];var xyz=new double[3];
        foreach(bool up in new[]{true,false}){
            double[] start={up?112:232,90,90,90,90}, end={up?232:112,90,90,90,90};
            for(int i=0;i<320;i++)Arm.Step(start,q,xyz);
            Check(Arm.Near(q,start,.1,.1),"J1 initial pose");
            double center=0,edge=0;
            for(int i=0;i<320;i++){
                double prev=q[0];
                Arm.Step(end,q,xyz);
                double speed=(up?1:-1)*(q[0]-prev)/.02;
                if(prev>150 && prev<190)center=Math.Max(center,speed);
                double left=Math.Abs(end[0]-prev);
                if(left>5 && left<14)edge=Math.Max(edge,speed);
            }
            Check(center>48 && edge>14 && edge<26,"J1 approach speed");
            Check(Arm.Near(q,end,.1,.1),"J1 at limit");
        }
    }
    static void TestWindow(){
        new Application();
        var sim=new Simulator();
        var sliders=(Slider[])typeof(Simulator).GetField("sliders",BindingFlags.NonPublic|BindingFlags.Instance).GetValue(sim);
        Check(sliders[0].Minimum==112 && sliders[0].Maximum==232,"J1 slider cable limits");
        var step=typeof(Simulator).GetMethod("Advance",BindingFlags.NonPublic|BindingFlags.Instance);
        Action<string> click=id=>sim.Get<Button>(id).RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
        for(int i=0;i<230;i++)step.Invoke(sim,null);
        Check(sim.Get<TextBlock>("tcp").Text.Contains("175.9") && !sim.Get<Button>("transfer").IsEnabled,"offline window");
        click("open");click("home");click("record");
        for(int i=0;i<5;i++)step.Invoke(sim,null);
        click("record");
        string path=Path.Combine(Simulator.Root,"simulation_angles.txt");
        Check(File.ReadAllLines(path).Length==6,"log length");
        click("record");step.Invoke(sim,null);click("record");
        var lines=File.ReadAllLines(path);
        Check(lines.Length==2 && lines[1].StartsWith("0\t") && lines[1].Split('\t').Length==26,"log restart");
    }
    static void TestPromptPreference(){
        string file=Path.Combine(Simulator.Root,"test-settings","motion-prompt.txt");
        var step=typeof(Simulator).GetMethod("Advance",BindingFlags.NonPublic|BindingFlags.Instance);
        var update=typeof(Simulator).GetMethod("Update",BindingFlags.NonPublic|BindingFlags.Instance);
        Simulator sim=null;
        Action restart=()=>{
            Ready();sim=new Simulator(file,t);
            for(int i=0;i<230;i++)step.Invoke(sim,null);
            update.Invoke(sim,null);
            Check(writes.Count==0,"no motion on launch");
        };
        Action<string> click=id=>{
            var button=sim.Get<Button>(id);
            Check(button.IsEnabled && button.Visibility==Visibility.Visible,"available button "+id);
            button.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
        };
        Action prepare=()=>{click("transfer");AtStart();update.Invoke(sim,null);};
        restart();
        var inputs=(TextBox[])typeof(Simulator).GetField("angles",BindingFlags.NonPublic|BindingFlags.Instance).GetValue(sim);
        foreach(string value in new[]{"250","75"}){
            inputs[0].Text=value;
            var button=sim.Get<Button>("transfer");
            Check(!button.IsEnabled,"invalid J1 disables transfer");
            button.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
            Check(writes.Count==0,"previous target not sent");
        }
        restart();prepare();
        var skip=sim.Get<CheckBox>("skipPrompt");
        Check(t.Confirming && skip.Visibility==Visibility.Visible && skip.IsChecked==false,"initial dialog");
        skip.IsChecked=true;click("cancel");prepare();
        Check(t.Confirming && skip.IsChecked==false && !File.Exists(file),"cancel forgets checkbox");
        skip.IsChecked=true;now+=30001;click("confirm");
        Check(t.Ready && !File.Exists(file),"expired confirmation cannot save preference");
        prepare();skip.IsChecked=true;click("confirm");
        Check(File.Exists(file) && sim.Get<Button>("restorePrompt").Visibility==Visibility.Visible,"opt in");
        restart();prepare();
        Check(!t.Confirming && writes.Count==2 && !t.Running,"skip survives restart");
        AtStart();Acks();AtGoal();update.Invoke(sim,null);
        Check(t.Ready && writes.Count==4,"no automatic J5");
        click("onlyJaw");AtGoal();update.Invoke(sim,null);
        Check(t.Confirming && sim.Get<CheckBox>("skipPrompt").Visibility==Visibility.Collapsed,"J5 only");
        click("cancel");click("restorePrompt");restart();prepare();
        Check(t.Confirming && sim.Get<Button>("restorePrompt").Visibility==Visibility.Collapsed,"restore survives restart");
        File.WriteAllText(file,"unknown");restart();prepare();
        Check(t.Confirming,"invalid setting requires confirmation");
    }
    [STAThread] public static int Main(){
        try{
            Simulator.InitializePhysics();TestTransfer();TestZeroMargin();TestElbow();TestTableClearance();
            TestBaseTurn();TestDirectTransfer();TestModel();TestBaseApproach();TestWindow();TestPromptPreference();
            Console.WriteLine("PASS "+checks+" checks");return 0;
        }catch(Exception e){Console.Error.WriteLine(e);return 1;}
        finally{Arm.Shutdown();}
    }
}
