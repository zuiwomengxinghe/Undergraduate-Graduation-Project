# Windows PowerShell or PowerShell 7. Uses the installed Simplified Chinese desktop voice.
param(
    [Parameter(Mandatory=$true)][string]$Output,
    [int]$Rate=1
)
$ErrorActionPreference = 'Stop'
$folder = [IO.Path]::GetFullPath($Output)
[void][IO.Directory]::CreateDirectory($folder)
$source = Join-Path $PSScriptRoot 'narration.json'
$lines = Get-Content -Raw -Encoding UTF8 -LiteralPath $source | ConvertFrom-Json
$speaker = New-Object -ComObject SAPI.SpVoice
try {
    $voices = $speaker.GetVoices('Language=804')
    if ($voices.Count -lt 1) { throw 'Install a Simplified Chinese SAPI desktop voice.' }
    $speaker.Voice = $voices.Item(0)
    Write-Output $speaker.Voice.GetDescription()
    $speaker.Rate=$Rate
    $index = 0
    foreach ($line in $lines) {
        $index++
        $path = Join-Path $folder ('{0:00}.wav' -f $index)
        $audio = New-Object -ComObject SAPI.SpFileStream
        try {
            $audio.Open($path,3,$false)
            $speaker.AudioOutputStream=$audio
            [void]$speaker.Speak($line.text)
        } finally {
            $audio.Close()
            [void][Runtime.InteropServices.Marshal]::ReleaseComObject($audio)
        }
    }
    Write-Output ("Saved {0} voice lines." -f $index)
} finally {
    [void][Runtime.InteropServices.Marshal]::ReleaseComObject($speaker)
}
