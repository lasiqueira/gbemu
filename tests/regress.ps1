# Runs the headless Blargg regression and diffs it against the stored baseline.
# Usage (from the repo root): .\tests\regress.ps1 [-Update]
param(
    [string]$Exe = '.\build\bin\Release\gbemu.exe',
    [string]$Baseline = 'tests\regress_baseline.txt',
    [string]$Out = 'build\regress_latest.txt',
    [switch]$Update # overwrite the baseline with this run
)
$runs = @(
    @('cpu_instrs\cpu_instrs.gb', 'dmg'), @('instr_timing\instr_timing.gb', 'dmg'),
    @('mem_timing\mem_timing.gb', 'dmg'), @('mem_timing-2\mem_timing.gb', 'dmg'),
    @('oam_bug\oam_bug.gb', 'dmg'), @('dmg_sound\dmg_sound.gb', 'dmg'), @('halt_bug.gb', 'dmg'),
    @('cgb_sound\cgb_sound.gb', 'cgb'), @('interrupt_time\interrupt_time.gb', 'cgb'),
    @('cpu_instrs\cpu_instrs.gb', 'cgb'), @('instr_timing\instr_timing.gb', 'cgb'),
    @('mem_timing\mem_timing.gb', 'cgb'), @('mem_timing-2\mem_timing.gb', 'cgb'), @('halt_bug.gb', 'cgb')
)
$header = '^(Game Boy Emulator|ROM loaded|Model selected|CGB mode|DMG compatibility|Starting emulation)'
$lines = foreach ($r in $runs) {
    Get-ChildItem -Path gb-test-roms-master -Filter *.sav -Recurse | Remove-Item -Force
    "== $($r[0]) [$($r[1])]"
    & $Exe "gb-test-roms-master\$($r[0])" --headless "--model=$($r[1])" |
        Where-Object { $_ -notmatch $header -and $_.Trim() -ne '' }
}
Get-ChildItem -Path gb-test-roms-master -Filter *.sav -Recurse | Remove-Item -Force
$lines | Set-Content $Out

if ($Update) { Copy-Item $Out $Baseline; "Baseline updated: $Baseline"; exit 0 }
$diff = Compare-Object (Get-Content $Baseline) (Get-Content $Out)
if ($diff) { $diff | Format-Table -AutoSize | Out-String -Width 200; 'REGRESSION CHANGED'; exit 1 }
'REGRESSION IDENTICAL'
