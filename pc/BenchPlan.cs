// Все координаты в мм, в системе основания. Выбор точки сам по себе не передаёт команду.
static class BenchPlan
{
    public static double[] Point(string series, bool end)
    {
        switch (series) {
            case "IK01": return end ? new double[]{108,127,35} : new double[]{150,38,38};
            case "TEACH":
            case "IK02": return end ? new double[]{108,127,75} : new double[]{150,38,75};
            case "IK03": return end ? new double[]{150,38,160} : new double[]{150,38,75};
            default: return null;
        }
    }
}
