using System;
using System.Globalization;
using System.Runtime.InteropServices;
using System.Text;
using System.Text.RegularExpressions;

// Everything here is transport independent. Tests feed the same lines as the board.
static class Arm {
    const double MinSensorAngle = -10;
    public static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    public static readonly double[] Home = {160,90,90,90,90};
    public static readonly string[] Names = {"Основание","Плечо","Локоть","Кисть","Губки"};
    [DllImport("ArmPhysics.dll")] public static extern int Init(byte[] xml,StringBuilder error,int size);
    [DllImport("ArmPhysics.dll")] public static extern void Shutdown();
    [DllImport("ArmPhysics.dll")] public static extern int Step(double[] goal,[Out] double[] state,[Out] double[] xyz);
    [DllImport("ArmPhysics.dll")] static extern int TableContact(double[] q);
    [DllImport("ArmPhysics.dll")] public static extern int IK(double[] xyz,double[] current,[In,Out] double[] q);
    [DllImport("ArmPhysics.dll")] public static extern void FK(double[] q,[Out] double[] points);
    public static double[] Points(double[] q) { var p=new double[15]; FK(q,p); return p; }
    public static string Angles(double[] q) {
        return string.Format(Inv,"J1  {0:0.0}°     J2  {1:0.0}°     J3  {2:0.0}°     J4  {3:0.0}°",q[0],q[1],q[2],q[3]);
    }
    public static bool Legal(double[] q,bool sensor) {
        if(q==null || q.Length!=5 || !BaseLimits.Allows(q[0],sensor)) return false;
        // Показания датчиков у нижнего упора могут выйти за шкалу. Цели от 0 до 90°.
        double min=sensor?MinSensorAngle:0;
        for(int i=1;i<4;i++) {
            if(!(q[i]>=min && q[i]<=(sensor?94:90)))return false;
        }
        return sensor ? q[4]>=MinSensorAngle && q[4]<100 : q[4]==0 || q[4]==90;
    }
    public static bool Near(double[] a,double[] b,double baseTol,double servoTol) {
        for(int i=0;i<4;i++) if(!(Math.Abs(a[i]-b[i])<=(i==0?baseTol:servoTol)))return false;
        return true;
    }
    public static bool Reached(double[] measured,double[] goal) {
        if(!Legal(measured,true) || !Legal(goal,false))return false;
        // Сохраняем исходные углы для FK, отображения и проверки смещения руки.
        var q=(double[])measured.Clone();
        for(int i=1;i<4;i++)q[i]=Math.Max(0,q[i]);
        return Near(q,goal,.7,1.8);
    }
    public static string Clearance(double[] q) {
        if(TableContact(q)!=0)return "Контакт со столом";
        var p=Points(q);
        // The base guard covers both endpoints and the palm between them.
        for(int k=0;k<=11;k++) {
            double t=k/11.0, x=p[9]+t*(p[12]-p[9]), y=p[10]+t*(p[13]-p[10]);
            double z=p[11]+t*(p[14]-p[11]);
            if(z<85 && x*x+y*y<3600)return "Слишком близко к основанию";
        }
        return null;
    }
    public static string CheckPath(double[] from,double[] to) {
        if(!Legal(from,true)||!Legal(to,false))return "Угол вне диапазона";
        // JOY lets J2 rise independently. Check both this path and joint interpolation.
        double seconds=.02;
        for(int j=0;j<4;j++)seconds=Math.Max(seconds,Math.Abs(from[j]-to[j])/(j==0?54:60));
        for(int n=0;n<=120;n++) {
            var q=(double[])from.Clone();
            for(int j=0;j<4;j++) q[j]+=(to[j]-q[j])*n/120.0;
            string reason=Clearance(q);
            if(reason!=null)return reason;
            if(to[1]>from[1]){
                q[1]=Math.Min(to[1],from[1]+60*seconds*n/120.0);
                reason=Clearance(q); if(reason!=null)return reason;
            }
        }
        return null;
    }
}

sealed class Transfer {
    enum Phase { Closed, Probe, Idle, Read, Prepare, Confirm, Recheck, Moving, Verify, Jaw, JawReport, Stop, Fault }
    Phase state;
    readonly Action<string> write;
    readonly Func<long> time;
    long deadline, probeAt;
    bool identified,grip,direct;
    int acks;
    double[] target,first,sample;
    public double[] Measured {get;private set;}
    public string Message {get;private set;}
    public bool Ready { get {return state==Phase.Idle && identified;} }
    public bool Confirming { get {return state==Phase.Confirm;} }
    public bool JawOnly {get;private set;}
    public bool CanStop {get{return identified && state!=Phase.Closed;}}
    public bool Running {get{return state==Phase.Moving || state==Phase.Verify || state==Phase.Jaw || state==Phase.JawReport || state==Phase.Stop;}}
    public bool Busy {get{return state!=Phase.Idle && state!=Phase.Closed && state!=Phase.Fault;}}
    public bool Failed {get{return state==Phase.Fault;}}
    public bool Connected {get{return identified;}}
    public Transfer(Action<string> tx,Func<long> clock){write=tx;time=clock;Disconnect("Плата не подключена");}
    void Set(Phase next,string msg,int ms=0){
        state=next;Message=msg;deadline=ms>0?time()+ms:0;
    }
    public void Disconnect(string msg){
        identified=false; Measured=null;sample=first=target=null;
        Set(Phase.Closed,msg);
    }
    public void Connect() {
        Disconnect("");probeAt=time()+1800;
        Set(Phase.Probe,"Жду Arduino Mega…",7400);
    }
    void Fail(string why){
        target=null;sample=first=null;
        Set(Phase.Fault,why+" · Повторной отправки нет. Переподключитесь.");
    }
    public void Tick(){
        if(deadline!=0 && time()>=deadline) {
            if(Confirming) Cancel();
            else Fail(Running?"Нет ответа. Состояние руки неизвестно":"Истекло время ожидания платы");
        }
        if(state==Phase.Probe && time()>=probeAt){probeAt=time()+1400;write("?\n");}
    }
    void Read(Phase next){
        sample=null;Set(next,"Сверяю углы и координаты с платой…",2800);write("pos\n");
    }
    public void Refresh(){if(Ready)Read(Phase.Read);}
    public void Prepare(double[] q,bool jaws,bool skipPrompt=false) {
        if(!Ready || !Arm.Legal(q,false))return;
        direct=skipPrompt;
        target=(double[])q.Clone();grip=jaws;JawOnly=false;Read(Phase.Prepare);
    }
    public void PrepareJaw(double jaw) {
        if(!Ready || (jaw!=0 && jaw!=90))return;
        target=new double[5];target[4]=jaw;grip=true;JawOnly=true;Read(Phase.Prepare);
    }
    void SendJaw(){
        Set(Phase.Jaw,"Отправляю команду J5…",3000);
        write(target[4]==0?"grip open\n":"grip close\n");
    }
    public void Cancel(){if(Confirming){target=null;Set(Phase.Idle,"Перенос отменён");}}
    public bool Confirm(){
        if(!Confirming)return false;
        if(time()>=deadline){Cancel();return false;}
        Read(Phase.Recheck);
        return true;
    }
    public void Stop(){
        if(!CanStop)return;
        target=null;Set(Phase.Stop,"Запрошен STOP · приводы освобождаются",2400);
        write("stop\n");
    }
    static readonly Regex angles=new Regex(@"^deg J1=(-?\d+\.?\d*) J2=(-?\d+\.?\d*) J3=(-?\d+\.?\d*) J4=(-?\d+\.?\d*) J5=(-?\d+\.?\d*)$");
    static readonly Regex coords=new Regex(@"^FK mm X=(-?\d+\.?\d*) Y=(-?\d+\.?\d*) Z=(-?\d+\.?\d*)(?: |$)");
    static double[] Parse(Regex format,string line,int n) {
        var match=format.Match(line);if(!match.Success)return null;
        var values=new double[n];
        for(int i=0;i<n;i++)if(!double.TryParse(match.Groups[i+1].Value,NumberStyles.Float,Arm.Inv,out values[i]))return null;
        return values;
    }
    public void Line(string line) {
        if(deadline!=0 && time()>=deadline)Tick();
        if(state==Phase.Closed || state==Phase.Fault)return;
        if(line.StartsWith("Mega arm ready")) {
            if(state!=Phase.Probe) {identified=false;Fail("Плата перезапустилась");}
            else probeAt=time()+80;
            return;
        }
        if(state==Phase.Probe){
            if(line.StartsWith("OK serial 115200; end commands")) {identified=true;Read(Phase.Read);}
            return;
        }
        if(state==Phase.Stop) {
            if(line=="OK stopped")Set(Phase.Idle,"Остановлено · приводы освобождены");
            return;
        }
        if(line.StartsWith("ERR ") || line.StartsWith("FAULT ") || line.StartsWith("BUSY ") || line.StartsWith("WATCH ")) {
            Fail(line);return;
        }
        if(state==Phase.Moving) {
            if(line.StartsWith("OK target J1=")){
                var pos=Parse(angles,"deg "+line.Substring(10),5);
                if(pos==null || acks>=4){Fail("Некорректный ответ платы");return;}
                for(int i=0;i<=acks;i++) {
                    if(!(Math.Abs(pos[i]-target[i])<=.11)){Fail("Плата вернула другую цель");return;}
                }
                ++acks;
            } else if(line=="OK reached" && acks==4)Read(Phase.Verify);
            return;
        }
        if(state==Phase.Jaw) {
            if(line=="OK reached" || line=="OK target J5 already requested") {
                Set(Phase.JawReport,"Проверяю выход D11…",2800);
                write("diag\n");
            }
            return;
        }
        if(state==Phase.JawReport) {
            if(!line.StartsWith("J5 D11="))return;
            string expectedPulse=target[4]==0?"J5 D11=500us ":"J5 D11=2500us ";
            if(!line.StartsWith(expectedPulse)){Fail("Проверьте сигнал захвата · "+line);return;}
            Set(Phase.Idle,line+" · Сигнал задан, проверьте губки");
            return;
        }
        if(state!=Phase.Read && state!=Phase.Prepare && state!=Phase.Recheck && state!=Phase.Verify)return;
        if(line.StartsWith("deg ")) {
            sample=Parse(angles,line,5);
            if(!Arm.Legal(sample,true)) Fail("Недостоверные показания суставов");
            return;
        }
        if(sample==null || !line.StartsWith("FK mm "))return;
        var point=Parse(coords,line,3);var expected=Arm.Points(sample);
        if(point==null){Fail("Ошибка чтения FK");return;}
        double delta=0;
        for(int i=0;i<3;i++)delta+=Math.Pow(point[i]-expected[i+12],2);
        Measured=sample;
        if(!(delta<=100)){Fail("FK расходится с моделью больше чем на 10 мм. Проверьте привязку");return;}
        if(state==Phase.Read){Set(Phase.Idle,"Связь установлена · поза прочитана");return;}
        if(state==Phase.Verify) {
            if(!Arm.Reached(sample,target)){Fail("Поза не подтверждена датчиками");return;}
            if(grip)SendJaw();
            else Set(Phase.Idle,"Готово · J1–J4 подтверждены датчиками, J5 без изменений");
            return;
        }
        string why=JawOnly?null:Arm.CheckPath(sample,target);
        if(why!=null){Set(Phase.Idle,"Перенос заблокирован · "+why);return;}
        if(state==Phase.Prepare) {
            first=sample;
            // Only the dialog is optional. Both sensor reads and path checks still run.
            if(!JawOnly && direct)Read(Phase.Recheck);
            else Set(Phase.Confirm,"Сверьте углы перед физическим движением",30000);
            return;
        }
        if(!Arm.Near(sample,first,1,2)){Set(Phase.Idle,"Рука сместилась. Проверьте позу ещё раз");return;}
        if(JawOnly){SendJaw();return;}
        var packet=new StringBuilder();
        for(int i=0;i<4;i++)packet.AppendFormat(Arm.Inv,"goto {0} {1:0.0};",i+1,target[i]);
        acks=0;Set(Phase.Moving,"Рука движется · жду подтверждения J1–J4",15000);
        write(packet.ToString());
    }
}
