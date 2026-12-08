param(
    [int]$TimeoutSeconds = 60
)

Add-Type -AssemblyName System.Windows.Forms

$code = @'
using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using System.Text;

public static class WinTiler
{
    public delegate bool EnumProc(IntPtr hWnd, IntPtr lParam);

    [DllImport("user32.dll")]
    public static extern bool EnumWindows(EnumProc cb, IntPtr lParam);

    [DllImport("user32.dll", CharSet = CharSet.Unicode)]
    public static extern int GetWindowText(IntPtr hWnd, StringBuilder text, int count);

    [DllImport("user32.dll")]
    public static extern bool IsWindowVisible(IntPtr hWnd);

    [DllImport("user32.dll")]
    public static extern bool MoveWindow(IntPtr hWnd, int x, int y, int width, int height, bool repaint);

    [DllImport("user32.dll")]
    public static extern bool SetProcessDPIAware();

    private static List<IntPtr> handles = new List<IntPtr>();

    private static bool Callback(IntPtr hWnd, IntPtr lParam)
    {
        if (IsWindowVisible(hWnd))
        {
            StringBuilder title = new StringBuilder(512);
            GetWindowText(hWnd, title, title.Capacity);
            if (title.Length > 0)
            {
                handles.Add(hWnd);
            }
        }
        return true;
    }

    public static List<IntPtr> All()
    {
        handles.Clear();
        EnumWindows(Callback, IntPtr.Zero);
        return new List<IntPtr>(handles);
    }

    public static string Title(IntPtr hWnd)
    {
        StringBuilder title = new StringBuilder(512);
        GetWindowText(hWnd, title, title.Capacity);
        return title.ToString();
    }
}
'@

Add-Type -TypeDefinition $code
[void][WinTiler]::SetProcessDPIAware()

$area = [System.Windows.Forms.Screen]::PrimaryScreen.WorkingArea
$width = [int]([math]::Floor($area.Width / 2))
$height = [int]([math]::Floor($area.Height / 2))
$x0 = $area.X
$y0 = $area.Y

$rvizSlots = @(
    @{ x = $x0; y = $y0; name = 'top-left' },
    @{ x = $x0; y = $y0 + $height; name = 'bottom-left' },
    @{ x = $x0 + $width; y = $y0; name = 'top-right' }
)
$gazeboSlot = @{ x = $x0 + $width; y = $y0 + $height; name = 'bottom-right' }

$rvizAssignment = @{}
$gazeboAssigned = @{}
$nextRviz = 0
$deadline = (Get-Date).AddSeconds($TimeoutSeconds)

Write-Output "Tiling WSLg windows: ${width}x${height} at ($x0,$y0)"

while ((Get-Date) -lt $deadline) {
    foreach ($handle in [WinTiler]::All()) {
        $title = [WinTiler]::Title($handle)
        $key = $handle.ToString()

        if ($title -match '(?i)rviz') {
            if (-not $rvizAssignment.ContainsKey($key)) {
                # Map robot_N to a fixed quadrant when the title exposes it.
                $slot = $null
                if ($title -match 'robot_([1-3])') {
                    $index = [int]$Matches[1] - 1
                    if ($index -lt $rvizSlots.Count) {
                        $slot = $rvizSlots[$index]
                    }
                }
                if ($null -eq $slot) {
                    if ($nextRviz -ge $rvizSlots.Count) {
                        continue
                    }
                    $slot = $rvizSlots[$nextRviz]
                    $nextRviz++
                }
                $rvizAssignment[$key] = $slot
                Write-Output "RViz '$title' -> $($slot.name)"
            }
            $slot = $rvizAssignment[$key]
            [void][WinTiler]::MoveWindow(
                $handle, $slot.x, $slot.y, $width, $height, $true)
        }
        elseif ($title -match '(?i)gazebo|gz sim|harmonic|collaborative_slam') {
            if (-not $gazeboAssigned.ContainsKey($key)) {
                $gazeboAssigned[$key] = $true
                Write-Output "Gazebo '$title' -> $($gazeboSlot.name)"
            }
            [void][WinTiler]::MoveWindow(
                $handle, $gazeboSlot.x, $gazeboSlot.y, $width, $height, $true)
        }
    }

    if ($nextRviz -ge 3 -and $gazeboAssigned.Count -ge 1) {
        Start-Sleep -Milliseconds 500
        break
    }
    Start-Sleep -Milliseconds 400
}

Write-Output 'Window tiling finished'
