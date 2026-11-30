# tagf-v3.7 스테이징 (TT-D-ERG, fcl.h 의 9) 을 태그 0~5 로 빌드하고, 보드만 시험(TAGF_BENCH) 5번 이미지를 하나 더 만든다.
# 소스: C:\n6\tagv3_stage39\tag (C:\n6\tagv3\tag 는 건드리지 않는다), FSBL main 은 v3.2 그대로 (C:\n6\tagv3_stage39\FSBL_main_v3.c,
#       C:\n6\tagv3\FSBL_main_v3.c 와 바이트가 같음 - 2026-11-29 확인).
# v3.6 판에서 바뀐 것: 소스 폴더, 판 이름, 파일 셋 더함 (ttderg.c, ttderg.h, ttderg_impl.inc - 시뮬레이터 쪽 C 판 v2 에 방 크기
#       상수 다섯을 실행 중 값으로 바꾼 것), 결과 이름 v37, 이미지 검사 (ttd_tick_d 가 들어 있고 ttd_tick_f 는 빠짐, 크기).
# 결과: C:\n6\b\n6_flight_tagf_v37_id<N>.bin, -trusted.bin
#       C:\n6\b\n6_flight_tagf_v37_id5_bench.bin, -trusted.bin (FC·노트북 없는 NUCLEO 용: 앵커 좌표를 펌웨어가 넣고 높이 1.0 m)
# 보드에는 쓰지 않는다. lfs<N> 프로젝트의 설정은 바꾸지 않는다: 보드만 시험 빌드 동안에만 lfs5 의 tagf_config.h 끝에
# 두 줄(TAGF_BENCH 1, TAGF_BENCH_HEIGHT_MM)을 더하고, 끝나면(실패해도) 바이트 그대로 되돌린다.
# 보드만 시험을 먼저 빌드하고 그다음 5번 보통 빌드를 하므로 lfs5 의 Debug ELF 는 보통 빌드로 남는다.
# 빌드 전에: tag\test_ttd.py, test_tgoto.py, test_nbr.py, test_fcl.py, test_ufuse.py, test_program_fcl.py 가 모두 통과했는지.
#
#   powershell -ExecutionPolicy Bypass -File C:\n6\b\build_v37_stage.ps1 | Tee-Object C:\n6\b\build_v37_stage_run.txt
#   powershell -ExecutionPolicy Bypass -File C:\n6\b\build_v37_stage.ps1 -Ids 3 -NoBench        # 3번만
#   powershell -ExecutionPolicy Bypass -File C:\n6\b\build_v37_stage.ps1 -BenchOnly -BenchHeightMm 800   # 보드만 시험만, 0.8 m
param(
    [int[]]$Ids = @(0, 1, 2, 3, 4, 5),
    [switch]$NoBench,
    [switch]$BenchOnly,
    [ValidateRange(0, 2500)][int]$BenchHeightMm = 1000,
    [switch]$Force,                      # CubeIDE(stm32cubeide*) 가 떠 있어도 빌드 (같은 프로젝트를 동시에 빌드하면 깨진다)
    [string]$Src = "C:\n6\tagv3_stage39\tag",   # v3.7b: -Src C:\n6\tagv3_stage40\tag -Ver tagf-v3.7b -Tag v37b
    [string]$Ver = "tagf-v3.7",
    [ValidatePattern('^v3[0-9a-z]+$')][string]$Tag = "v37"   # 결과 파일 이름 n6_flight_tagf_<Tag>_id<N>.bin
)
$ErrorActionPreference = 'Stop'
$ide = "C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\stm32cubeidec.exe"
$gbin = (Get-ChildItem "C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins\*gnu-tools-for-stm32*\tools\bin" -Directory | Select-Object -First 1).FullName
$sign = (Get-ChildItem "C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins\*cubeprogrammer*\tools\bin\STM32_SigningTool_CLI.exe" | Select-Object -First 1).FullName
$src = $Src
$fsblMain = Join-Path (Split-Path $Src -Parent) "FSBL_main_v3.c"
$ver = $Ver
$files = "fcl.c", "fcl.h", "flight.c", "flight.h", "upos.c", "upos.h", "ufuse.c", "ufuse.h", "sdlog.c", "sdlog.h", "frames.h", "radio.h",
         "ttderg.c", "ttderg.h", "ttderg_impl.inc"
if ($BenchOnly) { $Ids = @(); $NoBench = $false }

if (-not $Force) {
    $busy = Get-Process | Where-Object { $_.ProcessName -like 'stm32cubeide*' }
    if ($busy) { throw "CubeIDE 가 떠 있음 (다른 빌드 중일 수 있음): $(($busy | ForEach-Object { "$($_.ProcessName) $($_.Id)" }) -join ', '). 끝난 뒤 다시, 또는 -Force" }
}
foreach ($f in @("tag_f.c") + $files) { if (-not (Test-Path "$src\$f")) { throw "소스 없음: $src\$f" } }
if (-not (Test-Path $fsblMain)) { throw "FSBL main 없음: $fsblMain" }
if (-not (Select-String -Path "$src\tag_f.c" -Pattern "#define TAG_FW `"$ver`"" -SimpleMatch -Quiet)) { throw "$src\tag_f.c 의 TAG_FW 가 $ver 가 아님" }
if (-not (Select-String -Path "$src\ttderg_impl.inc" -Pattern "ttd_param.zeta_a" -SimpleMatch -Quiet)) { throw "$src\ttderg_impl.inc 가 v3.7 판(실행 중 상수)이 아님" }

# 한 프로젝트(lfs<i>)를 스테이징 소스로 빌드하고 서명한다. $name = 결과 파일 이름 끝 (id<N> 또는 id5_bench)
function Invoke-TagBuild([int]$i, [string]$name) {
    $e = "C:\n6\b\lfs$i\stm32_projects\FSBL\Core\UWB\Src\examples\ex_05b_ds_twr_resp"
    $m = "C:\n6\b\lfs$i\stm32_projects\FSBL\Core\Src\main.c"
    Copy-Item "$src\tag_f.c" "$e\ds_twr_responder.c" -Force
    foreach ($f in $files) { Copy-Item "$src\$f" "$e\$f" -Force }
    Copy-Item $fsblMain $m -Force
    # Copy-Item 은 옛 시각을 남겨 증분 빌드가 건너뛸 수 있다 -> 지금 시각으로
    Get-ChildItem $e -File | ForEach-Object { $_.LastWriteTime = Get-Date }
    (Get-Item $m).LastWriteTime = Get-Date
    $cfg = Get-Content "$e\tagf_config.h" -Raw
    $bench = $name -like '*bench*'
    # 설정이 이름과 맞는지 (보드만 시험 줄이 보통 빌드에 새어 들어가지 않게)
    if ($cfg -notmatch "#define TAGF_ID $i\b") { throw "${name}: lfs$i 의 tagf_config.h 가 TAGF_ID $i 가 아님" }
    if ($bench -ne ($cfg -match 'TAGF_BENCH')) { throw "${name}: tagf_config.h 의 TAGF_BENCH 가 이름과 안 맞음 (bench=$bench)" }
    $elf = "C:\n6\b\lfs$i\stm32_projects\FSBL\Debug\stm32_projects_FSBL.elf"
    $t0 = Get-Date
    $out = & $ide --launcher.suppressErrors -nosplash -application org.eclipse.cdt.managedbuilder.core.headlessbuild -data "C:\n6\b\ws_lfs$i" -build "stm32_projects_FSBL/Debug" 2>&1
    $out | Out-File "C:\n6\b\${Tag}_${name}_build.log" -Encoding utf8
    $fin = ($out | Select-String -Pattern "Build Finished" | Select-Object -Last 1).Line
    $errs = ($out | Select-String -Pattern " error|Error " | Select-Object -First 3) -join ' | '
    $ttdc = ($out | Select-String -Pattern 'ttderg\.c"' -SimpleMatch:$false | Select-Object -First 1)
    # 빌드가 정말 됐는지: '0 errors' 와 ELF 가 이번 빌드에서 새로 쓰였는지 (옛 ELF 로 이미지를 만들지 않게)
    if (-not $fin -or $fin -notmatch '\b0 errors') { throw "${name}: 빌드 실패 ($fin) $errs — C:\n6\b\${Tag}_${name}_build.log" }
    if (-not (Test-Path $elf) -or (Get-Item $elf).LastWriteTime -lt $t0) { throw "${name}: ELF 가 이번 빌드에서 새로 쓰이지 않음 ($elf)" }
    if (-not $ttdc) { throw "${name}: 빌드 기록에 ttderg.c 컴파일이 없음 (.cproject 에 파일이 안 들어갔나?)" }
    $b = "C:\n6\b\n6_flight_tagf_${Tag}_$name.bin"; $t = "C:\n6\b\n6_flight_tagf_${Tag}_$name-trusted.bin"
    & "$gbin\arm-none-eabi-objcopy.exe" -O binary $elf $b
    if ($LASTEXITCODE -ne 0 -or (Get-Item $b).LastWriteTime -lt $t0) { throw "${name}: objcopy 실패" }
    if (Test-Path $t) { Remove-Item $t -Confirm:$false }
    $so = & $sign -s -bin $b -nk -of 0x80000000 -t fsbl -o $t -hv 2.3 -align 2>&1
    if (-not (Test-Path $t) -or (Get-Item $t).LastWriteTime -lt $t0) { throw "${name}: 서명 실패: " + (($so | Select-Object -Last 2) -join ' ') }
    $hasVer = Select-String -Path $b -Pattern $ver -SimpleMatch -Quiet
    # 보드만 시험인지: ds_twr_responder 가 flight_bench 를 부르는 곳의 수 (보통 빌드는 0)
    $benchCalls = (& "$gbin\arm-none-eabi-objdump.exe" -d $elf | Select-String -Pattern 'bl\s+[0-9a-f]+ <flight_bench>').Count
    # TT-D-ERG: double 판이 들어 있고 (fcl.c 가 부름), float 판은 --gc-sections 로 빠졌는지. 크기 (RAM 256 KB, ROM 255 KB)
    $syms = & "$gbin\arm-none-eabi-nm.exe" $elf
    $hasD = [bool]($syms | Select-String -Pattern ' ttd_tick_d$')
    $hasF = [bool]($syms | Select-String -Pattern ' ttd_tick_f$')
    $size = ((& "$gbin\arm-none-eabi-size.exe" $elf) | Select-Object -Last 1) -replace '\s+', ' '
    $idline = (($cfg -split "`n" | Select-String -Pattern 'TAGF_ID|TAGF_BENCH').Line | ForEach-Object { $_.Trim() }) -join ' '
    $line = "${name}: $fin | version $ver in image: $hasVer | ttderg.c compiled: $([bool]$ttdc) | ttd_tick_d $hasD, ttd_tick_f $hasF (expect True, False) | size(text data bss) $size | flight_bench calls: $benchCalls | $idline | " + ("{0} B sha256 {1}" -f (Get-Item $t).Length, (Get-FileHash $t).Hash.Substring(0, 8))
    $line
    if (-not $hasVer) { throw "${name}: 이미지에 $ver 글자가 없음" }
    if (-not $hasD -or $hasF) { throw "${name}: ttd_tick_d/ttd_tick_f 가 기대와 다름 (d $hasD, f $hasF)" }
    if ($bench -and $benchCalls -lt 1) { throw "${name}: 보드만 시험 이미지인데 flight_bench 를 부르지 않음" }
    if (-not $bench -and $benchCalls -ne 0) { throw "${name}: 비행 이미지에 flight_bench 부름이 $benchCalls 개 (보드만 시험이 새어 들어감)" }
}

# 보드만 시험 (lfs5 = 태그 5번): tagf_config.h 에 두 줄을 잠깐 더한다
if (-not $NoBench) {
    $cfgPath = "C:\n6\b\lfs5\stm32_projects\FSBL\Core\UWB\Src\examples\ex_05b_ds_twr_resp\tagf_config.h"
    $orig = [IO.File]::ReadAllBytes($cfgPath)
    $text = [Text.Encoding]::ASCII.GetString($orig)
    if ($text -match 'TAGF_BENCH') { throw "$cfgPath 에 이미 TAGF_BENCH 가 있음 (지난 빌드가 중간에 멈췄나?). 손으로 지운 뒤 다시" }
    if ($text -notmatch '#define TAGF_ID 5\b' -or $text -notmatch '#define TAGF_FLIGHT 1\b') { throw "$cfgPath 가 태그 5번 비행용 설정이 아님" }
    try {
        $add = "#define TAGF_BENCH 1`r`n#define TAGF_BENCH_HEIGHT_MM $BenchHeightMm`r`n"
        [IO.File]::WriteAllBytes($cfgPath, [Text.Encoding]::ASCII.GetBytes($text.TrimEnd([char[]]"`r`n") + "`r`n" + $add))
        Invoke-TagBuild 5 "id5_bench"
    } finally {
        [IO.File]::WriteAllBytes($cfgPath, $orig)
        (Get-Item $cfgPath).LastWriteTime = Get-Date   # 다음 빌드가 ds_twr_responder.c 를 다시 컴파일하게
    }
    $back = [IO.File]::ReadAllBytes($cfgPath)
    if ([Convert]::ToBase64String($back) -ne [Convert]::ToBase64String($orig)) { throw "$cfgPath 를 되돌리지 못함" }
    "lfs5 tagf_config.h 되돌림 (바이트 같음)"
}

foreach ($i in $Ids) {
    Invoke-TagBuild $i "id$i"
}
