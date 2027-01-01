using System;

internal static class AskPass
{
    private static int Main()
    {
        string pw = Environment.GetEnvironmentVariable("SQ_SSH_PW") ?? "";
        Console.WriteLine(pw);
        return 0;
    }
}
