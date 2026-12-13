function Get-CardBackupStore {
    $store = (Get-Content -LiteralPath "$PSScriptRoot\backup-dir.txt" -Raw).Trim()
    if (![IO.Path]::IsPathFullyQualified($store) -or [IO.Path]::GetFileName($store) -ne 'card-backups') {
        throw '请检查 card-tools\backup-dir.txt 中的备份路径。'
    }
    foreach ($directory in @((Split-Path -Parent $store), $store)) {
        $item = Get-Item -LiteralPath $directory -Force -ErrorAction Stop
        if (!$item.PSIsContainer -or $item.FullName -ne $directory -or ($item.Attributes -band [IO.FileAttributes]::ReparsePoint)) {
            throw "备份目录无效或为链接，请检查 $directory"
        }
    }
    return $store
}

function Get-RobotCard {
    $candidates = @(foreach ($volume in Get-Volume) {
        if ($volume.DriveType -ne 'Removable' -or $volume.FileSystem -ne 'FAT32' -or
            $volume.FileSystemLabel -ne 'BOOT' -or $volume.DriveLetter -notmatch '^[A-Z]$') { continue }
        $boot = Get-Partition -DriveLetter $volume.DriveLetter
        $disk = Get-Disk -Number $boot.DiskNumber
        if ($disk.IsBoot -or $disk.IsSystem -or $disk.IsOffline -or $disk.IsClustered -or
            $disk.BusType -notin @('USB','SD','MMC') -or $disk.LogicalSectorSize -ne 512 -or
            $disk.PartitionStyle -ne 'MBR' -or $disk.Signature -ne 2143197215 -or $disk.Size -lt 164MB -or
            $boot.PartitionNumber -ne 1 -or $boot.Offset -ne 1MB -or $boot.Size -ne 60MB -or $boot.MbrType -ne 12) { continue }
        $parts = @(Get-Partition -DiskNumber $disk.Number | Sort-Object Offset)
        if ($parts.Count -ne 2 -or $parts[1].Offset -ne 61MB -or $parts[1].Size -ne 100MB -or
            $parts[1].MbrType -ne 131 -or $parts[1].AccessPaths) { continue }
        $drive = "$($volume.DriveLetter):"
        $missing = @('starryos.uimg','aka-00-sg2002.dtb','boot_cmd.txt','fip.bin' | Where-Object {
            ![IO.File]::Exists("$drive\$_")
        })
        if ($missing.Count -gt 0) { continue }
        $identity = "$($disk.Number)|$($disk.UniqueId)|$($disk.Size)|$($volume.Path)|$drive"
        [pscustomobject]@{
            Number = $disk.Number
            Drive = $drive
            Size = [long]$disk.Size
            Name = $disk.FriendlyName
            ReadOnly = $disk.IsReadOnly
            Key = [Convert]::ToHexString([Security.Cryptography.SHA256]::HashData([Text.Encoding]::UTF8.GetBytes($identity)))
        }
    })
    if ($candidates.Count -ne 1) {
        throw "找到 $($candidates.Count) 张匹配的小车卡。请只连接一张已有 AKA-00 系统的测试卡，确保 BOOT 分区有盘符。不要格式化。"
    }
    return $candidates[0]
}
