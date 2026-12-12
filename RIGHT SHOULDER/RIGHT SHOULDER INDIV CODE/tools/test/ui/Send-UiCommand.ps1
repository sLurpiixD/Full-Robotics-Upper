<#
.SYNOPSIS
    Types a UI CLI command into the running Kinect Motion Lab console.
.DESCRIPTION
    This is the approved GUI control path. It attaches to the console owned by
    the running EXE and injects one command line, so the GUI is driven through
    its terminal without moving the mouse, changing window focus or using a
    keyboard macro. Do not replace it with global input.
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true, Position = 0)]
    [string]$Command,
    [string]$ProcessName = "RightShoulder",
    [int]$ProcessId = 0
)

$ErrorActionPreference = "Stop"

Add-Type @"
using System;
using System.Runtime.InteropServices;

public static class ConsoleInjector
{
    [StructLayout(LayoutKind.Explicit, CharSet = CharSet.Unicode)]
    public struct KEY_EVENT_RECORD
    {
        [FieldOffset(0)] public bool bKeyDown;
        [FieldOffset(4)] public ushort wRepeatCount;
        [FieldOffset(6)] public ushort wVirtualKeyCode;
        [FieldOffset(8)] public ushort wVirtualScanCode;
        [FieldOffset(10)] public char UnicodeChar;
        [FieldOffset(12)] public uint dwControlKeyState;
    }

    [StructLayout(LayoutKind.Explicit)]
    public struct INPUT_RECORD
    {
        [FieldOffset(0)] public ushort EventType;
        [FieldOffset(4)] public KEY_EVENT_RECORD KeyEvent;
    }

    [DllImport("kernel32.dll", SetLastError = true)]
    public static extern bool AttachConsole(uint dwProcessId);

    [DllImport("kernel32.dll", SetLastError = true)]
    public static extern bool FreeConsole();

    [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
    public static extern IntPtr CreateFileW(string fileName, uint desiredAccess,
        uint shareMode, IntPtr security, uint creation, uint flags, IntPtr template);

    [DllImport("kernel32.dll", SetLastError = true)]
    public static extern bool CloseHandle(IntPtr handle);

    [DllImport("kernel32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
    public static extern bool WriteConsoleInputW(IntPtr hConsoleInput,
        INPUT_RECORD[] lpBuffer, uint nLength, out uint lpNumberOfEventsWritten);

    public static bool Inject(uint pid, string text)
    {
        FreeConsole();
        if (!AttachConsole(pid))
            return false;

        // The host std handles still point at the pipes that launched
        // PowerShell, so read the attached console directly instead.
        IntPtr input = CreateFileW("CONIN$", 0xC0000000u, 3u, IntPtr.Zero, 3u, 0u, IntPtr.Zero);
        if (input == IntPtr.Zero || input == new IntPtr(-1))
        {
            FreeConsole();
            return false;
        }

        string line = text + "\r";
        INPUT_RECORD[] records = new INPUT_RECORD[line.Length * 2];
        int index = 0;
        foreach (char c in line)
        {
            INPUT_RECORD down = new INPUT_RECORD();
            down.EventType = 1;
            down.KeyEvent.bKeyDown = true;
            down.KeyEvent.wRepeatCount = 1;
            down.KeyEvent.UnicodeChar = c;
            down.KeyEvent.wVirtualKeyCode = c == (char)13 ? (ushort)13 : (ushort)0;
            records[index++] = down;

            INPUT_RECORD up = new INPUT_RECORD();
            up.EventType = 1;
            up.KeyEvent.bKeyDown = false;
            up.KeyEvent.wRepeatCount = 1;
            up.KeyEvent.UnicodeChar = c;
            up.KeyEvent.wVirtualKeyCode = c == (char)13 ? (ushort)13 : (ushort)0;
            records[index++] = up;
        }

        uint written;
        bool ok = WriteConsoleInputW(input, records, (uint)records.Length, out written);
        CloseHandle(input);
        FreeConsole();
        return ok;
    }
}
"@

$process = if ($ProcessId -gt 0) {
    Get-Process -Id $ProcessId -ErrorAction Stop
} else {
    Get-Process -Name $ProcessName -ErrorAction Stop | Select-Object -First 1
}
$sent = [ConsoleInjector]::Inject([uint32]$process.Id, $Command)
if (-not $sent) {
    throw "Could not attach to the console of $ProcessName ($($process.Id)). Start the EXE normally so it owns a console."
}
Write-Output ("SENT=" + $Command)