using System;
using System.IO;
using System.IO.Ports;
using System.Reflection;
using System.Text;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Markup;
using System.Windows.Threading;
using System.Windows.Input;
using System.Runtime.InteropServices;
using System.Diagnostics;
using System.Globalization;
using System.Linq;

[assembly: AssemblyTitle("Манипулятор · MuJoCo")]
[assembly: AssemblyProduct("Manipulator Simulator")]
[assembly: AssemblyCopyright("Медведев В. Д. · МАИ · 2027")]

sealed class Simulator {
    public static readonly string Root=AppDomain.CurrentDomain.BaseDirectory;
    static readonly string Folder=Path.Combine(Root,"pc","simulator");
    [DllImport("kernel32",CharSet=CharSet.Unicode,SetLastError=true)]
    static extern IntPtr LoadLibraryEx(string path,IntPtr handle,uint flags);
    public static void InitializePhysics() {
        foreach(string dll in new[]{"mujoco.dll","ArmPhysics.dll"})
            if(LoadLibraryEx(Path.Combine(Folder,dll),IntPtr.Zero,0x900)==IntPtr.Zero)
                throw new Exception(dll+" · "+new System.ComponentModel.Win32Exception(Marshal.GetLastWin32Error()).Message);
        var xml=File.ReadAllBytes(Path.Combine(Folder,"Arm.xml")); Array.Resize(ref xml,xml.Length+1);
        var error=new StringBuilder(1024);
        if(Arm.Init(xml,error,error.Capacity)!=337) throw new Exception("MuJoCo · "+error);
    }

    public readonly Window Window;
    readonly Scene scene;
    readonly SerialPort board=new SerialPort(){BaudRate=115200,WriteTimeout=350,ReadTimeout=150};
    readonly Stopwatch clock=Stopwatch.StartNew();
    readonly DispatcherTimer timer=new DispatcherTimer();
    readonly Transfer link;
    readonly string promptFile;
    readonly Slider[] sliders=new Slider[4];
    readonly TextBox[] angles=new TextBox[4];
    readonly double[] target=(double[])Arm.Home.Clone(), actual=(double[])Arm.Home.Clone(), xyz=new double[3];
    string pending="";
    bool updating,dirty,settled,confirmShown,opened,direct;
    long simMs,logStart,lastTick;
    int stable;
    StreamWriter writer;
    public T Get<T>(string name) where T:class {return (T)Window.FindName(name);}
    Button B(string name){return Get<Button>(name);}
    TextBlock L(string name){return Get<TextBlock>(name);}
    ComboBox Ports {get{return Get<ComboBox>("port");}}
    CheckBox Jaws {get{return Get<CheckBox>("jaws");}}
    public Simulator() : this(Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                                         "Manipulator","Simulator","motion-prompt.txt"),null) {}
    internal Simulator(string promptFile,Transfer transport) {
        this.promptFile=promptFile;
        using(var stream=Assembly.GetExecutingAssembly().GetManifestResourceStream("Panel.xaml"))
            Window=(Window)XamlReader.Load(stream);
        Window.MaxHeight=SystemParameters.WorkArea.Height;
        Window.Height=Math.Min(Window.Height,SystemParameters.WorkArea.Height-8);
        Window.Width=Math.Min(Window.Width,SystemParameters.WorkArea.Width-8);
        link=transport??new Transfer(cmd=>board.Write(cmd),()=>clock.ElapsedMilliseconds);
        scene=new Scene(Get<Viewport3D>("viewport"),Path.Combine(Folder,"Parts.mesh"));
        for(int i=0;i<4;i++)AddJoint(i);
        B("resetView").Click+=(s,e)=>scene.Reset();
        B("solve").Click+=(s,e)=>Solve();
        foreach(string name in new[]{"x","y","z"}){
            var field=Get<TextBox>(name);
            field.TextChanged+=(s,e)=>{if(!updating){dirty=true;Hint("Нажмите «Рассчитать и показать в 3D»");Update();}};
            field.KeyDown+=(s,e)=>{if(e.Key==Key.Enter){Solve();e.Handled=true;}};
        }
        B("home").Click+=(s,e)=>SetTarget(Arm.Home,true);
        B("open").Click+=(s,e)=>Grip(0);
        B("shut").Click+=(s,e)=>Grip(90);
        B("onlyJaw").Click+=(s,e)=>Communicate(()=>link.PrepareJaw(target[4]));
        B("scan").Click+=(s,e)=>Scan();
        B("connect").Click+=(s,e)=>Connect();
        B("read").Click+=(s,e)=>Communicate(link.Refresh);
        B("stop").Click+=(s,e)=>Communicate(link.Stop);
        B("transfer").Click+=(s,e)=>{
            if(CanTransfer())Communicate(()=>link.Prepare(target,Jaws.IsChecked==true,direct));
        };
        B("confirm").Click+=(s,e)=>Communicate(()=>{
            if(link.Confirm() && !link.JawOnly && Get<CheckBox>("skipPrompt").IsChecked==true)
                SaveDirect(true);
        });
        B("restorePrompt").Click+=(s,e)=>SaveDirect(false);
        B("cancel").Click+=(s,e)=>{link.Cancel();Update();};
        B("record").Click+=(s,e)=>ToggleLog();
        Window.PreviewKeyDown+=(s,e)=>{
            if(e.Key==Key.Escape && link.Confirming){link.Cancel();Update();e.Handled=true;}
        };
        Window.Closing+=(s,e)=>{
            if(link.Running && MessageBox.Show(Window,"Рука может продолжить движение. Закрыть соединение?",
                "Движение не подтверждено",MessageBoxButton.YesNo,MessageBoxImage.Warning,MessageBoxResult.No)!=MessageBoxResult.Yes)e.Cancel=true;
        };
        Window.Closed+=(s,e)=>{timer.Stop();CloseLog();Disconnect("Отключено");board.Dispose();};
        Scan();SetTarget(Arm.Home,false);Solve();
        Hint("Пример из IK. Измените XYZ или углы. На плату ничего не передаётся.");
        try{ShowDirect(File.Exists(promptFile) && File.ReadAllText(promptFile)=="direct");}
        catch(IOException){ShowDirect(false);}
        catch(UnauthorizedAccessException){ShowDirect(false);}
        Advance();Update();
        timer.Interval=TimeSpan.FromMilliseconds(15);
        timer.Tick+=(s,e)=>Tick();
        Window.Loaded+=(s,e)=>{lastTick=clock.ElapsedMilliseconds;timer.Start();};
    }
    void AddJoint(int i){
        var row=new DockPanel{Margin=new Thickness(0,6,0,6)};
        var caption=new TextBlock{Text="J"+(i+1)+"   "+Arm.Names[i],Width=110,FontWeight=FontWeights.SemiBold,VerticalAlignment=VerticalAlignment.Center};
        var input=angles[i]=new TextBox{Width=59,ToolTip="Угол в градусах · Enter"};
        var slider=sliders[i]=new Slider{Minimum=i==0?BaseLimits.Min:0,Maximum=i==0?BaseLimits.Max:90,TickFrequency=.1,IsSnapToTickEnabled=true,
            SmallChange=.1,LargeChange=1,VerticalAlignment=VerticalAlignment.Center,Margin=new Thickness(0,0,9,0)};
        if(i==0)slider.ToolTip=input.ToolTip="J1 · "+BaseLimits.Min+"–"+BaseLimits.Max+"° · ограничение по проводам";
        DockPanel.SetDock(input,Dock.Right);row.Children.Add(input);row.Children.Add(caption);row.Children.Add(slider);
        Get<StackPanel>("joints").Children.Add(row);
        slider.ValueChanged+=(s,e)=>{if(!updating){var copy=(double[])target.Clone();copy[i]=slider.Value;SetTarget(copy,true);}};
        // Пока ввод не проверен, нельзя отправить предыдущую позу кнопкой «Передать сразу».
        bool edited=false;
        input.TextChanged+=(s,e)=>{
            edited=!updating;
            if(!edited)return;
            dirty=true;
            Hint("J"+(i+1)+" · допустимо "+slider.Minimum+"–"+slider.Maximum+"° · Enter");
            Update();
        };
        input.KeyDown+=(s,e)=>{if(e.Key==Key.Enter){slider.Focus();e.Handled=true;}};
        input.LostKeyboardFocus+=(s,e)=>{
            if(updating || !edited)return;
            double v;
            if(!ReadNumber(input.Text,out v) || v<slider.Minimum || v>slider.Maximum)return;
            edited=false;
            var copy=(double[])target.Clone();copy[i]=v;SetTarget(copy,true);
        };
    }
    static string F(double n){return n.ToString("0.0",Arm.Inv);}
    static bool ReadNumber(string str,out double n){
        return double.TryParse(str.Trim().Replace(',','.'),NumberStyles.AllowDecimalPoint|NumberStyles.AllowLeadingSign,Arm.Inv,out n)
            && !double.IsNaN(n) && !double.IsInfinity(n);
    }
    void Hint(string text){L("tip").Text=text;}
    void ShowDirect(bool enabled){
        direct=enabled;
        B("transfer").Content=direct?"Передать сразу":"Передать на руку…";
        B("transfer").ToolTip=direct?"Переместить настоящую руку после проверок без дополнительного вопроса":null;
        B("restorePrompt").Visibility=direct?Visibility.Visible:Visibility.Collapsed;
    }
    void SaveDirect(bool enabled){
        try{
            Directory.CreateDirectory(Path.GetDirectoryName(promptFile));
            File.WriteAllText(promptFile,enabled?"direct":"ask");
            ShowDirect(enabled);
            return;
        }catch(IOException){}catch(UnauthorizedAccessException){}
        ShowDirect(false);
        Hint("Не удалось сохранить настройку. До перезапуска подтверждение включено.");
    }
    void Grip(int value){
        target[4]=value;stable=0;settled=false;
        B("open").Background=value==0?Brushes.PaleTurquoise:Brushes.AliceBlue;
        B("shut").Background=value==90?Brushes.PaleTurquoise:Brushes.AliceBlue;
        Update();
    }
    void SetTarget(double[] q,bool refreshXYZ){
        if(!Arm.Legal(q,false))return;
        updating=true;dirty=false;
        for(int i=0;i<4;i++){
            target[i]=Math.Round(q[i],1);sliders[i].Value=target[i];angles[i].Text=F(target[i]);
        }
        Grip((int)q[4]);
        var p=Arm.Points(target);
        if(refreshXYZ){
            Get<TextBox>("x").Text=F(p[12]);Get<TextBox>("y").Text=F(p[13]);Get<TextBox>("z").Text=F(p[14]);
        }
        Hint(Arm.Clearance(target)??"Цель модели  ·  "+F(p[12])+"   /   "+F(p[13])+"   /   "+F(p[14])+" мм");
        updating=false;
    }
    void Solve(){
        double[] input=new double[3];var q=(double[])target.Clone();
        for(int i=0;i<3;i++)if(!ReadNumber(Get<TextBox>("xyz"[i].ToString()).Text,out input[i]) || Math.Abs(input[i])>330){
            dirty=true;Hint("Проверьте координаты в миллиметрах");Update();return;
        }
        if(Arm.IK(input,target,q)!=0) {
            dirty=true;Hint("Точка недоступна с текущими ограничениями J1–J4");Update();return;
        }
        SetTarget(q,false);
    }
    void Scan(){
        try{
            string last=(string)Ports.SelectedItem;
            var names=SerialPort.GetPortNames().OrderBy(x=>x).ToArray();
            Ports.ItemsSource=names;
            Ports.SelectedItem=names.Contains(last)?last:names.Contains("COM5")?"COM5":names.Length==1?names[0]:null;
        }catch(Exception e){link.Disconnect(e.Message);}
    }
    void Connect() {
        if(opened){Disconnect("Порт закрыт");Update();return;}
        if(Ports.SelectedItem==null)return;
        Communicate(()=>{
            board.PortName=(string)Ports.SelectedItem;board.Open();opened=true;pending="";
            board.DiscardInBuffer();link.Connect();
        });
    }
    void Disconnect(string msg){
        opened=false;link.Disconnect(msg);pending="";
        try{board.Close();}catch(IOException){}catch(InvalidOperationException){}
    }
    void Communicate(Action action){
        try{action();}
        catch(UnauthorizedAccessException){Disconnect("Порт занят. Закройте монитор Arduino и Manipulator Control.");}
        catch(Exception ex){Disconnect("Связь потеряна · "+ex.Message);}
        Update();
    }
    void Poll(){
        if(!board.IsOpen)throw new IOException("Порт отключён");
        pending+=board.ReadExisting();
        int n;
        while((n=pending.IndexOf('\n'))>=0){
            string line=pending.Substring(0,n).TrimEnd('\r');pending=pending.Substring(n+1);
            if(!line.StartsWith("DATA,"))link.Line(line);
        }
        if(pending.Length>4096)throw new IOException("Некорректный ответ платы");
        link.Tick();
    }
    void Tick(){
        long now=clock.ElapsedMilliseconds;
        if(opened)Communicate(Poll);
        if(now-lastTick>100)lastTick=now-100;
        while(now-lastTick>=20){lastTick+=20;Advance();}
        Update();
    }
    void Advance(){
        int contacts=Arm.Step(target,actual,xyz);simMs+=20;
        string why=Arm.Clearance(target);
        if(contacts>0 || why!=null){
            stable=0;L("simulation").Text=contacts>0?"Контакт со столом":why;
            L("simulation").Foreground=Brushes.Firebrick;
        }else{
            stable=Arm.Near(actual,target,.15,.15) && Math.Abs(actual[4]-target[4])<1?stable+1:0;
            L("simulation").Text=stable>=6?"В позиции":"Движение";
            L("simulation").Foreground=Brushes.Teal;
        }
        settled=stable>=6;
        if(stable<=7 || stable%25==0){
            scene.Draw(actual);
            L("tcp").Text=string.Format(Arm.Inv,"X {0,6:0.0}    Y {1,6:0.0}    Z {2,6:0.0}",xyz[0],xyz[1],xyz[2]);
            L("virtualAngles").Text=Arm.Angles(actual);
        }
        if(writer!=null){
            try{
                var sb=new StringBuilder((simMs-logStart).ToString(Arm.Inv));
                foreach(var n in actual.Concat(Arm.Points(actual)).Concat(target))
                    sb.Append('\t').Append(n.ToString("0.000",Arm.Inv));
                writer.WriteLine(sb.ToString());
            }catch(Exception ex){CloseLog();Hint(ex.Message);}
        }
    }
    bool CanTransfer(){return link.Ready && !dirty && settled && Arm.Legal(target,false);}
    void Update(){
        B("connect").Content=opened?"Отключить":"Подключить";
        B("connect").IsEnabled=!link.Running && !link.Confirming && (opened||Ports.SelectedItem!=null);
        B("read").IsEnabled=link.Ready;
        B("onlyJaw").IsEnabled=link.Ready;
        Ports.IsEnabled=B("scan").IsEnabled=!opened;
        B("stop").IsEnabled=link.CanStop;
        B("transfer").IsEnabled=CanTransfer();
        B("restorePrompt").IsEnabled=!link.Busy;
        Jaws.IsEnabled=!link.Busy;
        Get<StackPanel>("controls").IsEnabled=!link.Busy;
        L("status").Text=opened?link.Message:link.Message+"   ·   Перед подключением установите руку на опору. Открытие порта может перезапустить Mega.";
        L("status").Foreground=link.Failed?Brushes.Firebrick:Brushes.DarkSlateGray;
        L("hardware").Text=link.Measured==null?"Стенд  ·  Arduino Mega 2560   /   115200   /   JOY":
            "Последний pos    "+Arm.Angles(link.Measured)+"     J5  "+F(link.Measured[4])+"°";
        if(confirmShown!=link.Confirming){
            confirmShown=link.Confirming;
            Get<Border>("confirmPanel").Visibility=confirmShown?Visibility.Visible:Visibility.Collapsed;
            if(confirmShown){
                var skip=Get<CheckBox>("skipPrompt");
                skip.IsChecked=false;
                skip.Visibility=link.JawOnly?Visibility.Collapsed:Visibility.Visible;
                L("confirmTitle").Text=link.JawOnly?"Управлять только настоящим захватом?":"Переместить настоящую руку?";
                L("before").Text=Arm.Angles(link.Measured);
                L("after").Text=link.JawOnly?"Положения J1–J4 не задаются":Arm.Angles(target);
                string jawCommand=target[4]==0?"Открыть губки":"Закрыть губки";
                L("jawText").Text=link.JawOnly?jawCommand:(Jaws.IsChecked==true?jawCommand+" после движения":"J5 останется без изменений");
                B("confirm").Content=link.JawOnly?jawCommand:"Выполнить движение";
                B("cancel").Focus();
            }
        }
    }
    void CloseLog(){
        if(writer!=null)try{writer.Dispose();}catch(IOException){}
        writer=null;B("record").Content="Записать симуляцию в TXT";
    }
    void ToggleLog(){
        if(writer!=null){CloseLog();Hint("Сохранено в simulation_angles.txt");return;}
        try{
            writer=new StreamWriter(Path.Combine(Root,"simulation_angles.txt"),false,new UTF8Encoding(true));
            writer.AutoFlush=true;logStart=simMs+20;
            writer.WriteLine("model_ms\tJ1_deg\tJ2_deg\tJ3_deg\tJ4_deg\tJ5_deg\tbase_x_mm\tbase_y_mm\tbase_z_mm\tshoulder_x_mm\tshoulder_y_mm\tshoulder_z_mm\telbow_x_mm\telbow_y_mm\telbow_z_mm\twrist_x_mm\twrist_y_mm\twrist_z_mm\tgrip_x_mm\tgrip_y_mm\tgrip_z_mm\tgoal_J1\tgoal_J2\tgoal_J3\tgoal_J4\tgoal_J5");
            B("record").Content="Остановить запись  ·  50 Гц";
        }catch(Exception ex){CloseLog();Hint(ex.Message);}
    }
    [STAThread] public static void Main(){
        try{
            InitializePhysics();var app=new Application();var sim=new Simulator();
            app.Run(sim.Window);Arm.Shutdown();
        }catch(Exception ex){MessageBox.Show(ex.GetBaseException().Message,"Манипулятор · ошибка",MessageBoxButton.OK,MessageBoxImage.Error);}
    }
}
