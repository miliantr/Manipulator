using System;
using System.IO;
using System.Text;
using System.Diagnostics;
using System.Windows.Forms;

sealed partial class Recorder
{
    readonly Button trialButton = ButtonFor("Начать опыт");
    readonly Label trialInfo = Caption("");
    ComboBox series;
    Button pointA,pointB;
    NumericUpDown[] ikFields;
    StreamWriter trial;
    string trialName;
    int samples;
    bool trialPending;
    bool TrialActive { get { return trialPending || trial != null; } }
    string TrialDirectory { get { return Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "experiments"); } }

    void AddTrialControls(TableLayoutPanel layout)
    {
        var row = Row();
        series = Choices(row, "Серия", "FREE", "IK01", "IK02", "IK03", "TEACH", "STATIC", "FK", "J1", "J2", "J3", "J4");
        pointA = AddButton(row,"A → XYZ",delegate { FillPoint(false); });
        pointB = AddButton(row,"B → XYZ",delegate { FillPoint(true); });
        series.SelectedIndexChanged += delegate { RefreshTrialControls(); };
        row.Controls.Add(trialButton);
        trialButton.Click += delegate { Send(TrialActive ? "log off" : "log exp"); };
        AddButton(row, "Анализ…", delegate {
            try {
                Process.Start(Path.Combine(AppDomain.CurrentDomain.BaseDirectory,"Trajectories.exe"));
            } catch (Exception e) { Note(e.Message); }
        });
        row.Controls.Add(trialInfo);
        AddRow(layout,row);
        FormClosing += delegate { FinishTrial("window closed"); };
    }

    void FillPoint(bool end)
    {
        var xyz = BenchPlan.Point(series.Text,end);
        if (mode != "ik" || xyz == null) return;
        for (int i=0; i<3; ++i) ikFields[i].Value = (decimal)xyz[i];
    }

    void RefreshTrialControls()
    {
        if (series == null) return;
        pointA.Enabled = pointB.Enabled = mode == "ik" && BenchPlan.Point(series.Text,false) != null;
        series.Enabled = !TrialActive;
        trialButton.Enabled = connected && !waiting && !capturing;
        SetCaption(trialButton, TrialActive ? "Завершить опыт" : "Начать опыт");
        if (trialPending) trialInfo.Text = english ? "Waiting for modes-28…" : "Жду ответ modes-28…";
        else if (trialName != null)
            trialInfo.Text = (trial != null ? "●  " : "") + trialName + "   ·   " + samples;
        else trialInfo.Text = "MuJoCo  /  50 Hz";
    }

    bool BeforeTrialCommand(string cmd)
    {
        if (cmd.Equals("log exp", StringComparison.OrdinalIgnoreCase)) {
            if (TrialActive || waiting || capturing) return false;
            trialPending = true;
            RefreshCapture();
        }
        if (TrialActive && cmd.Equals("log on", StringComparison.OrdinalIgnoreCase)) {
            Note(english ? "Finish the trial first." : "Сначала завершите опыт.");
            return false;
        }
        if (trial != null) WriteTrial("> " + cmd);
        return true;
    }

    void WriteTrial(string line)
    {
        try {
            trial.WriteLine(line);
            if (line.StartsWith("EXP,") && ++samples % 10 == 0) RefreshTrialControls();
        } catch (Exception e) {
            Note(e.Message);
            FinishTrial("write error");
        }
    }

    void FinishTrial(string reason)
    {
        if (!TrialActive) return;
        trialPending = false;
        var stream = trial; trial = null;
        if (stream != null) {
            try {
                using (stream) stream.WriteLine("# end " + reason);
                Note(Path.Combine(TrialDirectory,trialName));
            } catch (Exception e) { Note(e.Message); }
        }
        RefreshCapture();
    }

    bool TrialLine(string line)
    {
        if (line == "OK log exp" && trialPending) {
            try {
                Directory.CreateDirectory(TrialDirectory);
                string name = series.Text + "_" + mode + "_" + DateTime.Now.ToString("yyyyMMdd_HHmmss_fff") + ".arm.txt";
                var stream = new FileStream(Path.Combine(TrialDirectory,name),FileMode.CreateNew,FileAccess.Write,FileShare.Read);
                trial = new StreamWriter(stream,new UTF8Encoding(false));
                trial.AutoFlush = true;
                trialName = name; samples = 0;
                WriteTrial("# ARM1 " + series.Text);
            } catch(Exception e) { Note(e.Message); FinishTrial("open error"); }
            trialPending = false;
            RefreshCapture();
        }
        if (trial != null && !line.StartsWith("DATA,")) WriteTrial(line);
        if (line == "OK log off") FinishTrial("complete");
        else if (line.StartsWith("OK mode ") || line.StartsWith("Mega arm ready") ||
                 (trialPending && (line.StartsWith("ERR ") || line.StartsWith("BUSY "))))
            FinishTrial("interrupted");
        return line.StartsWith("EXP,") || line.StartsWith("REF,");
    }
}
