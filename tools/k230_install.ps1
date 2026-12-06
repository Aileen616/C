# 从命令行更新现有 H7PICK 开机模块。相机保持 USB 连接，传输走 Windows MTP。
[CmdletBinding()]
param([string]$Source = (Join-Path $PSScriptRoot '..\K230\h7_pick_preview.py'))
$ErrorActionPreference = 'Stop'
$shell = New-Object -ComObject Shell.Application
$devices = @($shell.NameSpace(17).Items() | Where-Object Name -eq 'CanMV')
if ($devices.Count -ne 1) { throw '请连接一块 CanMV，并确认能看到板上 sdcard。' }
$sd = $devices[0].GetFolder.Items() | Where-Object Name -eq 'sdcard'
$folder = ($sd.GetFolder.Items() | Where-Object Name -eq 'H7PICK').GetFolder
$sourcePath = (Get-Item -LiteralPath $Source).FullName
$expected = (Get-FileHash -LiteralPath $sourcePath).Hash
$id = [guid]::NewGuid().ToString('N').Substring(0,8)
$temp = (New-Item -ItemType Directory -Path (Join-Path ([IO.Path]::GetTempPath()) "canmv-$id")).FullName
$name = 'h7_pick_preview.py'
function Read-BoardHash([string]$remote, [string]$subfolder) {
    $local = (New-Item -ItemType Directory -Path (Join-Path $temp $subfolder)).FullName
    $entry = $folder.ParseName($remote)
    if (!$entry) { throw "板端找不到 $remote" }
    $shell.NameSpace($local).CopyHere($entry,20)
    $file = Join-Path $local $remote
    for ($i=0; $i -lt 50; $i++) {
        if ((Test-Path -LiteralPath $file) -and (Get-Item -LiteralPath $file).Length -gt 0) {
            return (Get-FileHash -LiteralPath $file).Hash
        }
        Start-Sleep -Milliseconds 200
    }
    throw "读回超时 $remote"
}
if ((Read-BoardHash $name 'original') -ne $expected) {
    $stage = "$id.tmp"
    $backup = "$id.bak"
    Copy-Item -LiteralPath $sourcePath -Destination (Join-Path $temp $stage)
    $folder.CopyHere((Join-Path $temp $stage),20)
    if ((Read-BoardHash $stage 'staged') -ne $expected) { throw '暂存文件校验失败' }
    $folder.ParseName($name).Name = $backup
    try {
        $folder.ParseName($stage).Name = $name
        if ((Read-BoardHash $name 'installed') -ne $expected) { throw '正式文件校验失败' }
    } catch {
        if ($folder.ParseName($name)) { $folder.ParseName($name).Name = "$id.bad" }
        $folder.ParseName($backup).Name = $name
        throw
    }
}
Write-Output "Verified /sdcard/H7PICK/$name SHA256=$expected"
