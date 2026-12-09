param([string]$Docx, [string]$Pdf)
$w = New-Object -ComObject Word.Application
$d = $null
try {
  $d = $w.Documents.Open($Docx, $false, $true, $false)
  $d.ExportAsFixedFormat($Pdf, 17)
} finally {
  if ($d -ne $null) { try { $d.Close(0) } catch {} }
  try { if ($w.Documents.Count -eq 0) { $w.Quit(0) } } catch {}
}
