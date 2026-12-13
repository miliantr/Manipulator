using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Reflection;
using System.Text;
using System.Windows.Forms;

[assembly: AssemblyTitle("Manipulator Control System")]
[assembly: AssemblyDescription("Manipulator Control System")]
[assembly: AssemblyProduct("Manipulator Control")]
[assembly: AssemblyCopyright("V. D. Medvedev, Moscow Aviation Institute (MAI), 2027")]

sealed class AngleFile : IDisposable
{
    const string Header = "session\tdevice_ms\tmode\tphase\tJ1_deg\tJ2_deg\tJ3_deg\tJ4_deg\tJ5_deg" +
        "\tbase_x_mm\tbase_y_mm\tbase_z_mm\tshoulder_x_mm\tshoulder_y_mm\tshoulder_z_mm" +
        "\telbow_x_mm\telbow_y_mm\telbow_z_mm\twrist_x_mm\twrist_y_mm\twrist_z_mm" +
        "\tgrip_x_mm\tgrip_y_mm\tgrip_z_mm";
    readonly string path;
    StreamWriter writer;
    public long Rows { get; private set; }

    public AngleFile(string path) { this.path = path; }

    public void Start()
    {
        writer = new StreamWriter(path, false, new UTF8Encoding(true));
        Rows = 0;
        writer.AutoFlush = true;
        writer.WriteLine(Header);
    }

    public bool Append(string line, int session)
    {
        string[] fields = line.Split(',');
        uint timestamp;
        if (fields.Length != 24 || fields[0] != "DATA" ||
            (fields[2] != "teach" && fields[2] != "ik") ||
            !uint.TryParse(fields[1], NumberStyles.None, CultureInfo.InvariantCulture, out timestamp))
            return false;
        for (int i = 4; i < fields.Length; i++)
        {
            if (fields[i].Length == 0) continue;
            double value;
            if (!double.TryParse(fields[i],
                NumberStyles.AllowLeadingSign | NumberStyles.AllowDecimalPoint,
                CultureInfo.InvariantCulture, out value) || double.IsNaN(value) || double.IsInfinity(value)) return false;
        }
        writer.WriteLine(session.ToString(CultureInfo.InvariantCulture) + "\t" + string.Join("\t", fields, 1, fields.Length - 1));
        Rows++;
        return true;
    }

    public void Dispose() { if (writer != null) { writer.Dispose(); writer = null; } }
}

sealed partial class Recorder : Form
{
    const int HistoryLimit = 50;
    static readonly Dictionary<string, string> EnglishText = new Dictionary<string, string> {
        { "Система управления манипулятором", "Manipulator Control System" },
        { "English", "Русский" },
        { "COM-порт", "COM port" },
        { "Обновить", "Refresh" },
        { "Подключить", "Connect" },
        { "Отключить", "Disconnect" },
        { "Режим", "Mode" },
        { "Стоп", "Stop" },
        { "Стартовая поза", "Start pose" },
        { "Открыть захват", "Open gripper" },
        { "Закрыть захват", "Close gripper" },
        { "Положение", "Position" },
        { "Диагностика", "Diagnostics" },
        { "Справка", "Help" },
        { "Связь (?)", "Check connection (?)" },
        { "Калибровка…", "Calibration…" },
        { "Команды режима", "Mode commands" },
        { "Выберите режим управления", "Select a control mode" },
        { "Команды {0}", "{0} commands" },
        { "Ответы платы", "Board responses" },
        { "Последние {0} команд", "Last {0} commands" },
        { "Отправить", "Send" },
        { "Записать траекторию", "Record trajectory" },
        { "Остановить обучение / движение", "Stop teaching / motion" },
        { "Воспроизвести", "Play" },
        { "Сохранить в EEPROM", "Save to EEPROM" },
        { "Загрузить из EEPROM", "Load from EEPROM" },
        { "Сустав", "Joint" },
        { "Угол / шаг, °", "Angle / step, °" },
        { "Задать угол", "Set angle" },
        { "Сместить на шаг", "Jog" },
        { "Отметить точку FK", "Mark FK point" },
        { "X, мм", "X, mm" },
        { "Y, мм", "Y, mm" },
        { "Z, мм", "Z, mm" },
        { "Губки", "Gripper" },
        { "Снять сигнал J5", "Disable J5 signal" },
        { "Сохранить", "Keep position" },
        { "Открыть", "Open" },
        { "Закрыть", "Close" },
        { "Проверить XYZ", "Preview XYZ" },
        { "Перейти в XYZ", "Move to XYZ" },
        { "Проверить текущую", "Preview current pose" },
        { "Проверить возврат в точку FK", "Preview return to FK point" },
        { "Вернуться в точку FK", "Return to FK point" },
        { "Калибровка", "Calibration" },
        { "Сохранённые знаки для pose", "Use saved signs for pose" },
        { "Ноль основания", "Set base zero" },
        { "Вертикально", "Vertical" },
        { "Горизонтально", "Horizontal" },
        { "По углам A, B, C", "Use angles A, B, C" },
        { "Начать запись в TXT", "Start TXT recording" },
        { "Начать опыт", "Start trial" },
        { "Завершить опыт", "Finish trial" },
        { "Анализ…", "Analyze…" },
        { "Серия", "Series" },
        { "Остановить запись в TXT", "Stop TXT recording" },
        { "Ожидание ответа платы", "Waiting for board response" },
        { "Идёт запись", "Recording" },
        { "Запись выключена", "Recording off" },
        { "{0}   |   строк: {1}   |   joint_angles.txt", "{0}   |   Rows: {1}   |   joint_angles.txt" },
        { "Не удалось получить список портов.", "Could not list COM ports." },
        { "Портов нет. Подключите плату и нажмите «Обновить».", "No ports found. Connect the board and click Refresh." },
        { "Нет подключения", "Disconnected" },
        { "{0} отключён", "{0} disconnected" },
        { "{0} недоступен", "{0} unavailable" },
        { "{0}: доступ запрещён. Закройте монитор порта и плоттер Arduino IDE, затем нажмите «Подключить».",
          "{0}: access denied. Close the Arduino IDE Serial Monitor and Serial Plotter, then click Connect." },
        { "{0} подключён", "{0} connected" },
        { "Ошибка записи joint_angles.txt: ", "Could not write joint_angles.txt: " },
    };
    bool english;
    readonly SerialPort port = new SerialPort { BaudRate = 115200 };
    readonly Timer timer = new Timer { Interval = 40 };
    readonly AngleFile file;
    readonly Action<string> writeCommand;
    readonly Label connection = Caption("");
    readonly ComboBox ports = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Width = 95 };
    readonly Button refreshPorts = ButtonFor("Обновить");
    readonly Label fileStatus = Caption("");
    readonly Button connect = ButtonFor("Подключить");
    readonly Button fileToggle = ButtonFor("Начать запись в TXT");
    readonly TextBox messages = new TextBox { Dock = DockStyle.Fill, Multiline = true,
        ReadOnly = true, ScrollBars = ScrollBars.Vertical };
    readonly TextBox entry = new TextBox { Dock = DockStyle.Fill };
    readonly ListBox history = new ListBox { Dock = DockStyle.Fill, IntegralHeight = false };
    readonly FlowLayoutPanel modes = Row(), common = Row(), actions = Row();
    readonly Dictionary<string, Button> modeButtons = new Dictionary<string, Button>();
    readonly Label modeHeading = Caption("Команды режима");
    readonly Button send = ButtonFor("Отправить");
    string mode = "", pending = "";
    bool connected, capturing, waiting;
    int session;
    // Each log-on acknowledgement belongs to a particular request, including typed commands.
    readonly Queue<long> logRequests = new Queue<long>();
    long captureRequest;

    Recorder() : this(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "joint_angles.txt"), null) { }

    internal Recorder(string path, Action<string> transport)
    {
        file = new AngleFile(path);
        writeCommand = transport ?? new Action<string>(port.WriteLine);
        Text = "Система управления манипулятором";
        Font = new Font("Segoe UI", 9);
        ClientSize = new Size(1050, 620);
        MinimumSize = new Size(760, 550);
        Padding = new Padding(12);

        var layout = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 1, RowCount = 0 };
        layout.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
        Controls.Add(layout);
        var link = Row();
        link.Controls.Add(Caption("COM-порт"));
        link.Controls.Add(ports);
        link.Controls.Add(refreshPorts);
        link.Controls.Add(connect);
        AddButton(link, "English", delegate {
            english = !english;
            ApplyLanguage(this);
            RefreshCapture();
        });
        link.Controls.Add(connection);
        refreshPorts.Click += delegate { RefreshPorts(); };
        ports.SelectedIndexChanged += delegate { connect.Enabled = connected || ports.SelectedItem != null; };
        connect.Click += delegate { if (connected) Disconnect(); else Open(); };
        AddRow(layout, link);

        modes.Controls.Add(Caption("Режим"));
        foreach (string value in new[] { "joy", "teach", "fk", "ik" })
            modeButtons[value] = AddCommand(modes, value.ToUpperInvariant(), "mode " + value);
        AddRow(layout, modes);
        AddCommand(common, "Стоп", "stop");
        AddCommand(common, "Стартовая поза", "start");
        AddCommand(common, "Открыть захват", "grip open");
        AddCommand(common, "Закрыть захват", "grip close");
        AddCommand(common, "Положение", "pos");
        AddCommand(common, "Диагностика", "diag");
        AddCommand(common, "Справка", "help");
        AddCommand(common, "Связь (?)", "?");
        AddButton(common, "Калибровка…", ShowCalibration);
        AddRow(layout, common);
        AddRow(layout, modeHeading);
        AddRow(layout, actions);
        var capture = Row();
        capture.Controls.Add(fileToggle);
        capture.Controls.Add(fileStatus);
        fileToggle.Click += delegate {
            Send(waiting || capturing ? "log off" : "log on");
        };
        AddRow(layout, capture);
        AddTrialControls(layout);

        var split = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 2, RowCount = 1 };
        split.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 69));
        split.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 31));
        split.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
        split.Controls.Add(Group("Ответы платы", messages), 0, 0);
        var historyGroup = Group("", history);
        SetCaption(historyGroup, "Последние {0} команд", HistoryLimit);
        split.Controls.Add(historyGroup, 1, 0);
        AddRow(layout, split, true);
        history.SelectedIndexChanged += delegate {
            if (history.SelectedItem != null) {
                entry.Text = (string)history.SelectedItem;
                entry.Focus();
                entry.Select(entry.TextLength, 0);
            }
        };
        var input = new TableLayoutPanel { Dock = DockStyle.Top, AutoSize = true, ColumnCount = 2 };
        input.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
        input.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
        entry.Anchor = AnchorStyles.Left | AnchorStyles.Right;
        input.Controls.Add(entry, 0, 0);
        input.Controls.Add(send, 1, 0);
        AddRow(layout, input);
        send.Click += delegate { SubmitEntry(); };
        entry.KeyDown += delegate(object sender, KeyEventArgs e) {
            if (e.KeyCode == Keys.Enter) { e.SuppressKeyPress = true; SubmitEntry(); }
        };

        port.WriteTimeout = 500;
        if (transport == null) Shown += delegate { RefreshPorts(); };
        timer.Tick += delegate { ReadPort(); };
        FormClosed += delegate { timer.Stop(); file.Dispose(); port.Dispose(); };
        SetConnected(false);
        ApplyLanguage(this);
    }

    string Translate(string key)
    {
        string value;
        return english && EnglishText.TryGetValue(key, out value) ? value : key;
    }

    void SetCaption(Control control, string key, params object[] args)
    {
        control.Tag = Tuple.Create(key, args);
        control.Text = string.Format(Translate(key), args);
    }

    void ApplyLanguage(Control control)
    {
        var caption = control.Tag as Tuple<string, object[]>;
        if (caption != null) {
            control.Text = string.Format(Translate(caption.Item1), caption.Item2);
        } else if (control is Label || control is ButtonBase || control is GroupBox || control is Form) {
            if (EnglishText.ContainsKey(control.Text)) SetCaption(control, control.Text);
        } else if (control is ComboBox && control.Tag is string[]) {
            var combo = (ComboBox)control;
            var choices = (string[])combo.Tag;
            int selected = combo.SelectedIndex;
            for (int i = 0; i < choices.Length; i++) combo.Items[i] = Translate(choices[i]);
            combo.SelectedIndex = selected;
        }
        foreach (Control child in control.Controls) ApplyLanguage(child);
    }

    static FlowLayoutPanel Row()
    {
        return new FlowLayoutPanel { Dock = DockStyle.Top, AutoSize = true,
            AutoSizeMode = AutoSizeMode.GrowAndShrink, WrapContents = true, Margin = Padding.Empty };
    }

    static Label Caption(string text)
    {
        return new Label { Text = text, AutoSize = true, Margin = new Padding(3, 8, 8, 5) };
    }

    static Button ButtonFor(string text)
    {
        return new Button { Text = text, AutoSize = true, AutoSizeMode = AutoSizeMode.GrowAndShrink,
            Padding = new Padding(7, 2, 7, 2), UseVisualStyleBackColor = true };
    }

    static Button AddButton(FlowLayoutPanel row, string label, Action click)
    {
        Button b = ButtonFor(label);
        b.Click += delegate { click(); };
        row.Controls.Add(b);
        return b;
    }

    Button AddCommand(FlowLayoutPanel row, string label, string cmd)
    {
        return AddButton(row, label, delegate { Send(cmd); });
    }

    static void AddRow(TableLayoutPanel layout, Control control, bool fill = false)
    {
        int n = layout.RowCount++;
        layout.RowStyles.Add(fill ? new RowStyle(SizeType.Percent, 100) : new RowStyle(SizeType.AutoSize));
        layout.Controls.Add(control, 0, n);
    }

    static GroupBox Group(string name, Control content)
    {
        var box = new GroupBox { Text = name, Dock = DockStyle.Fill, Padding = new Padding(7) };
        box.Controls.Add(content);
        return box;
    }

    static ComboBox Choices(FlowLayoutPanel row, string label, params string[] choices)
    {
        row.Controls.Add(Caption(label));
        var field = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Width = 100 };
        field.Items.AddRange(choices);
        if (Array.Exists(choices, EnglishText.ContainsKey)) field.Tag = choices;
        field.SelectedIndex = 0;
        row.Controls.Add(field);
        return field;
    }

    static NumericUpDown Number(FlowLayoutPanel row, string label, int min, int max)
    {
        row.Controls.Add(Caption(label));
        var field = new NumericUpDown { Minimum = min, Maximum = max, DecimalPlaces = 1, Width = 70 };
        row.Controls.Add(field);
        return field;
    }

    static string Value(NumericUpDown n) { return n.Value.ToString("0.#", CultureInfo.InvariantCulture); }

    void SetMode(string value)
    {
        if (mode == value) return;
        EndCapture();
        mode = value;
        foreach (var pair in modeButtons)
            pair.Value.BackColor = pair.Key == mode ? Color.LightBlue : SystemColors.Control;
        while (actions.Controls.Count > 0) actions.Controls[0].Dispose();
        if (mode == "") SetCaption(modeHeading, "Выберите режим управления");
        else SetCaption(modeHeading, "Команды {0}", mode.ToUpperInvariant());
        if (mode == "teach") {
            AddCommand(actions, "Записать траекторию", "record");
            AddCommand(actions, "Остановить обучение / движение", "stop");
            AddCommand(actions, "Воспроизвести", "play");
            AddCommand(actions, "Сохранить в EEPROM", "save");
            AddCommand(actions, "Загрузить из EEPROM", "load");
        } else if (mode == "joy" || mode == "fk") {
            ComboBox joint = Choices(actions, "Сустав", "J1", "J2", "J3", "J4");
            NumericUpDown angle = Number(actions, "Угол / шаг, °", -250, 250);
            AddButton(actions, "Задать угол", delegate { Send("goto " + (joint.SelectedIndex+1) + " " + Value(angle)); });
            AddButton(actions, "Сместить на шаг", delegate { Send("jog " + (joint.SelectedIndex+1) + " " + Value(angle)); });
            if (mode == "fk") AddCommand(actions, "Отметить точку FK", "pos");
        } else if (mode == "ik") {
            NumericUpDown x = Number(actions, "X, мм", -280, 280);
            NumericUpDown y = Number(actions, "Y, мм", -280, 280);
            NumericUpDown z = Number(actions, "Z, мм", 0, 330);
            ikFields = new[]{x,y,z};
            ComboBox grip = Choices(actions, "Губки", "Сохранить", "Открыть", "Закрыть");
            Func<string> jaws = delegate { return new[] { "", " 0", " 90" }[grip.SelectedIndex]; };
            Func<string> xyz = delegate { return Value(x) + " " + Value(y) + " " + Value(z) + jaws(); };
            AddButton(actions, "Проверить XYZ", delegate { Send("preview " + xyz()); });
            AddButton(actions, "Перейти в XYZ", delegate { Send("go " + xyz()); });
            AddCommand(actions, "Проверить текущую", "preview here");
            AddButton(actions, "Проверить возврат в точку FK", delegate { Send("preview last" + jaws()); });
            AddButton(actions, "Вернуться в точку FK", delegate { Send("go last" + jaws()); });
            AddCommand(actions, "Снять сигнал J5", "grip off");
        }
        ApplyLanguage(actions);
        RefreshCapture();
    }

    void ShowCalibration()
    {
        using (var dialog = new Form { Text = "Калибровка", Font = Font, ClientSize = new Size(700, 160),
            StartPosition = FormStartPosition.CenterParent, FormBorderStyle = FormBorderStyle.FixedDialog,
            MaximizeBox = false, MinimizeBox = false }) {
            var row = Row();
            dialog.Controls.Add(row);
            var signs = new ComboBox[4];
            for (int i = 0; i < signs.Length; ++i) signs[i] = Choices(row, "S" + (i+1), "+1", "-1");
            Func<string> suffix = delegate { return " " + string.Join(" ", Array.ConvertAll(signs, s => s.Text)); };
            row.SetFlowBreak(signs[3], true);
            NumericUpDown a = Number(row, "A, °", -180, 180);
            NumericUpDown b = Number(row, "B, °", -180, 180);
            NumericUpDown c = Number(row, "C, °", -180, 180);
            var saved = new CheckBox { Text = "Сохранённые знаки для pose", AutoSize = true };
            row.Controls.Add(saved);
            row.SetFlowBreak(saved, true);
            Action<string> apply = delegate(string text) { Send(text); dialog.Close(); };
            AddButton(row, "Ноль основания", delegate { apply("zero base"); });
            AddButton(row, "Вертикально", delegate { apply("zero up" + suffix()); });
            AddButton(row, "Горизонтально", delegate { apply("zero flat" + suffix()); });
            AddButton(row, "По углам A, B, C", delegate {
                apply("zero pose " + Value(a) + " " + Value(b) + " " + Value(c) + (saved.Checked ? "" : suffix()));
            });
            ApplyLanguage(dialog);
            dialog.ShowDialog(this);
        }
    }

    void SubmitEntry()
    {
        string text = entry.Text;
        entry.Clear();
        foreach (string part in text.Split(';')) {
            string cmd = string.Join(" ", part.Split((char[])null, StringSplitOptions.RemoveEmptyEntries));
            if (cmd.Length > 0) Send(cmd);
        }
    }

    void Send(string cmd)
    {
        if (!connected) return;
        if (!BeforeTrialCommand(cmd)) return;
        // Поле общее с jog. Смещение проверяет плата по текущей цели, а не по последнему pos.
        string[] fields = cmd.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
        double angle;
        if (fields.Length == 3 && fields[0].Equals("goto", StringComparison.OrdinalIgnoreCase) &&
            fields[1] == "1" && double.TryParse(fields[2], NumberStyles.Float, CultureInfo.InvariantCulture, out angle) &&
            !BaseLimits.Allows(angle)) {
            Note(string.Format(english ? "J1 cable limit · {0}–{1}°" : "J1 ограничен проводами · {0}–{1}°",
                               BaseLimits.Min, BaseLimits.Max));
            return;
        }
        try {
            writeCommand(cmd);
            if (string.Equals(cmd, "log on", StringComparison.OrdinalIgnoreCase)) {
                if (SupportsCapture && !waiting && !capturing) {
                    ++captureRequest;
                    waiting = true;
                    RefreshCapture();
                }
                logRequests.Enqueue(waiting ? captureRequest : -1);
            } else if (string.Equals(cmd, "log off", StringComparison.OrdinalIgnoreCase)) EndCapture();
            if (history.Items.Count == HistoryLimit) history.Items.RemoveAt(HistoryLimit - 1);
            history.Items.Insert(0, cmd);
            Note("> " + cmd);
        } catch (Exception error) { Disconnect(error); }
    }

    bool SupportsCapture { get { return mode == "teach" || mode == "ik"; } }

    void EndCapture()
    {
        waiting = capturing = false;
        file.Dispose();
        RefreshCapture();
    }

    void ReportCaptureError(Exception error)
    {
        EndCapture();
        Note(Translate("Ошибка записи joint_angles.txt: ") + error.Message);
    }

    void RefreshCapture()
    {
        fileToggle.Enabled = connected && SupportsCapture && !TrialActive;
        RefreshTrialControls();
        SetCaption(fileToggle, waiting || capturing ? "Остановить запись в TXT" : "Начать запись в TXT");
        string state = waiting ? "Ожидание ответа платы" : capturing ? "Идёт запись" : "Запись выключена";
        fileStatus.Text = string.Format(Translate("{0}   |   строк: {1}   |   joint_angles.txt"), Translate(state), file.Rows);
    }

    void SetConnected(bool value)
    {
        connected = value;
        ports.Enabled = refreshPorts.Enabled = !value;
        SetCaption(connect, value ? "Отключить" : "Подключить");
        connect.Enabled = value || ports.SelectedItem != null;
        modes.Enabled = common.Enabled = actions.Enabled = send.Enabled = entry.Enabled = value;
        RefreshCapture();
    }

    void Note(string line)
    {
        if (messages.TextLength > 32000) messages.Clear();
        messages.AppendText(line + Environment.NewLine);
    }

    void RefreshPorts()
    {
        try { SetPortList(SerialPort.GetPortNames()); }
        catch (Exception error) {
            SetPortList(new string[0]);
            SetCaption(connection, "Не удалось получить список портов.");
            Note(error.Message);
        }
    }

    void SetPortList(string[] names)
    {
        string previous = ports.SelectedItem as string;
        Array.Sort(names, StringComparer.OrdinalIgnoreCase);
        ports.Items.Clear();
        ports.Items.AddRange(names);
        int index = previous == null ? -1 : ports.Items.IndexOf(previous);
        if (index < 0) index = ports.Items.IndexOf("COM5");
        ports.SelectedIndex = index >= 0 ? index : (names.Length == 1 ? 0 : -1);
        connect.Enabled = ports.SelectedItem != null;
        SetCaption(connection, names.Length == 0 ? "Портов нет. Подключите плату и нажмите «Обновить»." : "Нет подключения");
    }

    void Disconnect(Exception error = null)
    {
        FinishTrial("disconnect");
        timer.Stop();
        SetConnected(false);
        EndCapture();
        SetMode("");
        pending = "";
        logRequests.Clear();
        try { if (port.IsOpen) port.Close(); }
        catch (Exception closeError) { Note(closeError.Message); }
        if (error is UnauthorizedAccessException) {
            SetCaption(connection, "{0}: доступ запрещён. Закройте монитор порта и плоттер Arduino IDE, затем нажмите «Подключить».", port.PortName);
        } else {
            SetCaption(connection, error == null ? "{0} отключён" : "{0} недоступен", port.PortName);
            if (error != null) Note(error.Message);
        }
    }

    void Open()
    {
        string selected = ports.SelectedItem as string;
        if (selected == null || connected) return;
        try {
            port.PortName = selected;
            port.Open();
            session++;
            pending = "";
            logRequests.Clear();
            SetConnected(true);
            SetCaption(connection, "{0} подключён", selected);
            entry.Focus();
            timer.Start();
        } catch (Exception error) { Disconnect(error); }
    }



    void ReadPort()
    {
        try {
            pending += port.ReadExisting();
            int end;
            while ((end = pending.IndexOf('\n')) >= 0) {
                string line = pending.Substring(0, end).TrimEnd('\r');
                pending = pending.Substring(end+1);
                HandleLine(line);
            }
        } catch (Exception error) { Disconnect(error); }
    }

    void HandleLine(string line)
    {
        if (TrialLine(line)) return;
        if (line.StartsWith("DATA,", StringComparison.Ordinal)) {
            if (mode.Length == 0) {
                if (line.Contains(",teach,")) SetMode("teach");
                else if (line.Contains(",ik,")) SetMode("ik");
            }
            if (!capturing) return;
            try {
                if (file.Append(line, session)) RefreshCapture();
            } catch (Exception error) {
                ReportCaptureError(error);
            }
            return;
        }
        Note(line);
        if (line.StartsWith("Mega arm ready", StringComparison.Ordinal)) {
            session++;
            logRequests.Clear();
            EndCapture();
            SetMode("joy");
        } else if (line.StartsWith("OK mode ", StringComparison.Ordinal)) {
            string next = line.Substring(8);
            if (modeButtons.ContainsKey(next)) SetMode(next);
        } else if (line == "OK log on" && logRequests.Count != 0) {
            if (logRequests.Dequeue() == captureRequest && waiting) {
                try {
                    file.Start();
                    waiting = false;
                    capturing = true;
                    RefreshCapture();
                } catch (Exception error) { ReportCaptureError(error); }
            }
        }
    }

    [STAThread]
    static void Main()
    {
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.Run(new Recorder());
    }
}
