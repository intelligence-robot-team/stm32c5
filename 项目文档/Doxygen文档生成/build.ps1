#Requires -Version 5.1
<#
.SYNOPSIS
    生成 Robot_Chassis_Arm 应用代码的 Doxygen API 文档。

.DESCRIPTION
    配置与生成物分离：
      - 本脚本与 Doxyfile 位于 项目文档/Doxygen文档生成/（入库）
      - 生成的 html/ 落在仓库根 docs/doxygen/html/（不入库）

    生成内容包括函数级调用图（call graph / caller graph）、头文件包含图，
    以及全部宏、枚举、结构体与静态变量的索引。

    前置条件：
      1. Doxygen 已安装且在 PATH 中（或用 -DoxygenExe 指定绝对路径）
      2. Graphviz 已安装，dot.exe 位于 C:\Program Files\Graphviz\bin
         （若不在该路径，修改 Doxyfile 的 DOT_PATH）

.PARAMETER Clean
    生成前先删除输出目录。图较多时建议定期清理，避免旧文件堆积。

.PARAMETER Open
    生成成功后自动在默认浏览器中打开首页。

.EXAMPLE
    .\项目文档\Doxygen文档生成\build.ps1 -Clean -Open
#>
param(
    [switch]$Clean,
    [switch]$Open,
    [string]$DoxygenExe = "doxygen"
)

$ErrorActionPreference = "Stop"

# 1：定位配置目录（本脚本所在目录）与输出目录（仓库根 docs/doxygen）
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$repoRoot = Split-Path -Parent (Split-Path -Parent $here)
$doxyfile = Join-Path $here "Doxyfile"
$outDir = Join-Path $repoRoot "docs\doxygen"
$htmlDir = Join-Path $outDir "html"
$warnLog = Join-Path $outDir "doxygen_warnings.log"

if (-not (Test-Path $doxyfile)) {
    throw "找不到 Doxyfile：$doxyfile"
}
if (-not (Get-Command $DoxygenExe -ErrorAction SilentlyContinue)) {
    throw "找不到 Doxygen 可执行文件：$DoxygenExe"
}

# 2：按需清理旧输出。WARN_LOGFILE 在 html 之外，需要单独清理
if ($Clean) {
    if (Test-Path $htmlDir) { Remove-Item $htmlDir -Recurse -Force }
    if (Test-Path $warnLog) { Remove-Item $warnLog -Force }
}
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

# 3：执行生成。Doxyfile 内 INPUT 等相对路径以 Doxyfile 所在目录为基准，
#    OUTPUT_DIRECTORY 在 Doxyfile 里已写成 ../../docs/doxygen
Push-Location $here
try {
    $sw = [Diagnostics.Stopwatch]::StartNew()
    & $DoxygenExe Doxyfile | Out-Null
    $code = $LASTEXITCODE
    $sw.Stop()
}
finally {
    Pop-Location
}

if ($code -ne 0) {
    throw "Doxygen 生成失败，退出码 $code"
}

# 4：汇总结果
$index = Join-Path $htmlDir "index.html"
if (-not (Test-Path $index)) {
    throw "生成结束但未找到 $index"
}

$svgCount = (Get-ChildItem $htmlDir -Filter *.svg -Recurse -ErrorAction SilentlyContinue).Count
$warnCount = 0
if (Test-Path $warnLog) { $warnCount = @(Get-Content $warnLog).Count }

Write-Host ("生成完成：{0:N1} 秒，{1} 张图，{2} 条警告" -f $sw.Elapsed.TotalSeconds, $svgCount, $warnCount)
Write-Host "首页：$index"
if ($warnCount -gt 0) { Write-Host "警告详情：$warnLog" }

# 5：按需打开浏览器
if ($Open) { Start-Process $index }
