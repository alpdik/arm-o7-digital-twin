$ErrorActionPreference = 'Stop'
$port = 'COM_PORT'
$failures = 0
while ($failures -lt 6) {
    $usb = [System.IO.Ports.SerialPort]::new($port,115200)
    $stage = 'detect'
    try {
        if ($port -notin [System.IO.Ports.SerialPort]::GetPortNames()) { throw 'Port missing' }
        $stage = 'open'
        $usb.DtrEnable = $true
        $usb.Open()
        $stage = 'read'
        $partial = ''
        $ticks = 0
        [Console]::Error.WriteLine("$port open (listen only). Move once, then release.")
        while ($usb.IsOpen) {
            Start-Sleep -Milliseconds 30
            if ((++$ticks % 30) -eq 0 -and $port -notin [System.IO.Ports.SerialPort]::GetPortNames()) { throw 'Port disappeared' }
            $partial += $usb.ReadExisting()
            while (($i = $partial.IndexOf([char]10)) -ge 0) {
                $line = $partial.Substring(0,$i).Trim()
                $partial = $partial.Substring($i+1)
                if ($line -match '^(UP|CENTER|DOWN)$') {
                    $failures = 0
                    [Console]::WriteLine($line)
                } elseif ($line) { [Console]::Error.WriteLine("ESP: $line") }
            }
            if ($partial.Length -gt 1024) { $partial = '' }
        }
        throw 'Port closed'
    } catch {
        $err = $_.Exception.GetBaseException()
        $failures++
        [Console]::WriteLine('!DISCONNECTED')
        [Console]::Error.WriteLine(('{0} {1} failed ({2}/6), {3} code={4}: {5}' -f $port,$stage,$failures,$err.GetType().Name,($err.HResult -band 65535),$err.Message))
    } finally {
        try { $usb.Dispose() } catch {}
    }
    if ($failures -lt 6) { Start-Sleep -Seconds 2 }
}
exit 1
