<#
.SYNOPSIS
    Dumps the terminal text of the running Kinect Motion Lab console.
.DESCRIPTION
    Attaches to the console owned by the running EXE and reads its screen
    buffer, so the CLI history can be inspected without touching the window.
#>
[CmdletBinding()]
param(
    [string]$ProcessName = "RightShoulder",
    [int]$MaxLines = 60,
    [int]$ProcessId = 0
)

$ErrorActionPreference = "Stop"

Add-Type @"
using System;
using System.Runtime.InteropServices;
using System.Text;

public static class ConsoleReader
{
    [StructLayout(LayoutKind.Sequential)]
    public struct COORD { public short X; public short Y; }

    [StructLayout(LayoutKind.Sequential)]
    public struct SMALL_RECT { public short Left; public short Top; public short Right; public short Bottom; }

    [StructLayout(LayoutKind.Sequential)]
    public struct CONSOLE_SCREEN_BUFFER_INFO
    {
        public COORD dwSize;
        public COORD dwCursorPosition;
        public ushort wAttributes;
        public SMALL_RECT srWindow;
        public COORD dwMaximumWindowSize;
    }

    [DllImport("kernel32.dll", SetLastError = true)]
    public static extern bool AttachConsole(uint pid);

    [DllImport("kernel32.dll", SetLastError = true)]
    public static extern bool FreeConsole();

    [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
    public static extern IntPtr CreateFileW(string name, uint access, uint share,
        IntPtr security, uint creation, uint flags, IntPtr template);

    [DllImport("kernel32.dll", SetLastError = true)]
    public static extern bool CloseHandle(IntPtr handle);

    [DllImport("kernel32.dll", SetLastError = true)]
    public static extern bool GetConsoleScreenBufferInfo(IntPtr output, out CONSOLE_SCREEN_BUFFER_INFO info);

    [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
    public static extern bool ReadConsoleOutputCharacterW(IntPtr output, StringBuilder text,
        uint length, COORD coord, out uint read);

    public static string Dump(uint pid, int maxLines)
    {
        FreeConsole();
        if (!AttachConsole(pid))
            return null;

        IntPtr output = CreateFileW("CONOUT$", 0xC0000000u, 3u, IntPtr.Zero, 3u, 0u, IntPtr.Zero);
        if (output == IntPtr.Zero || output == new IntPtr(-1))
        {
            FreeConsole();
            return null;
        }

        CONSOLE_SCREEN_BUFFER_INFO info;
        string result = null;
        if (GetConsoleScreenBufferInfo(output, out info))
        {
            int last = Math.Min(info.dwSize.Y - 1, info.dwCursorPosition.Y);
            int first = Math.Max(0, last - maxLines + 1);
            StringBuilder all = new StringBuilder();
            for (int y = first; y <= last; y++)
            {
                StringBuilder line = new StringBuilder(info.dwSize.X);
                COORD at = new COORD();
                at.X = 0;
                at.Y = (short)y;
                uint read;
                if (ReadConsoleOutputCharacterW(output, line, (uint)info.dwSize.X, at, out read))
                    all.AppendLine(line.ToString().TrimEnd());
            }
            result = all.ToString();
        }

        CloseHandle(output);
        FreeConsole();
        return result;
    }
}
"@

$process = if ($ProcessId -gt 0) {
    Get-Process -Id $ProcessId -ErrorAction Stop
} else {
    Get-Process -Name $ProcessName -ErrorAction Stop | Select-Object -First 1
}
$text = [ConsoleReader]::Dump([uint32]$process.Id, $MaxLines)
if ($null -eq $text) {
    throw "Could not read the console of $ProcessName ($($process.Id))."
}
Write-Output $text