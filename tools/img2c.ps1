# Convert a JPG/PNG photo to an STemWin 16bpp RGB565 C array.
# Usage: pwsh -File img2c.ps1 -Src <jpg> -OutC <bsp_photo.c> -W 96 -H 72
param(
    [string]$Src = 'C:\Users\HONOR\Desktop\v2-55267faa228b7e5d12de911c31671615_r.jpg',
    [string]$OutC = 'D:\q\Demo_Code\User\bsp_photo.c',
    [int]$W = 96,
    [int]$H = 72
)

Add-Type -AssemblyName System.Drawing

$srcImg = [System.Drawing.Image]::FromFile($Src)
$bmp = New-Object System.Drawing.Bitmap($W, $H)
$gr = [System.Drawing.Graphics]::FromImage($bmp)
$gr.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic
$gr.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::HighQuality
$gr.DrawImage($srcImg, 0, 0, $W, $H)
$gr.Dispose()
$srcImg.Dispose()

$vals = New-Object System.Collections.Generic.List[string]
for ($y = 0; $y -lt $H; $y++) {
    for ($x = 0; $x -lt $W; $x++) {
        $p = $bmp.GetPixel($x, $y)
        [int]$r5 = $p.R -shr 3; [int]$g6 = $p.G -shr 2; [int]$b5 = $p.B -shr 3
        [int]$c = ($r5 -shl 11) -bor ($g6 -shl 5) -bor $b5
        $vals.Add(('0x{0:X4}' -f $c))
    }
}
$bmp.Dispose()

$sb = New-Object System.Text.StringBuilder
[void]$sb.AppendLine('/* Auto-generated RGB565 bitmap, do not edit by hand. */')
[void]$sb.AppendLine('#include "bsp_photo.h"')
[void]$sb.AppendLine('')
[void]$sb.AppendFormat('const U16 PHOTO_IMG[{0}*{1}] = {{', $W, $H)
[void]$sb.AppendLine()
$line = 12
for ($i = 0; $i -lt $vals.Count; $i += $line) {
    $chunk = $vals.GetRange($i, [Math]::Min($line, $vals.Count - $i))
    [void]$sb.AppendLine(('  ' + ($chunk -join ', ') + ','))
}
[void]$sb.AppendLine('};')
[void]$sb.AppendLine('')
[void]$sb.AppendLine('const GUI_BITMAP bmPhoto = {')
[void]$sb.AppendFormat('  {0}, {1}, {0}*2, 16,', $W, $H)
[void]$sb.AppendLine()
[void]$sb.AppendLine('  (const U8 *)PHOTO_IMG,')
[void]$sb.AppendLine('  0,')
[void]$sb.AppendLine('  &GUI_BitmapMethods565')
[void]$sb.AppendLine('};')

[System.IO.File]::WriteAllText($OutC, $sb.ToString(), [System.Text.Encoding]::ASCII)
Write-Output ("Wrote {0}  ({1}x{2}, {3} pixels)" -f $OutC, $W, $H, $vals.Count)
