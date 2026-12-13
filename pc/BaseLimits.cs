// Углы J1 в шкале AS5600. Пределы команд совпадают с Kinematics.h.
static class BaseLimits
{
    public const int Min = 112, Max = 232;
    const int FeedbackMargin = 5;

    public static bool Allows(double angle, bool sensor = false)
    {
        int margin = sensor ? FeedbackMargin : 0;
        return angle >= Min - margin && angle <= Max + margin;
    }
}
