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
        $usb.WriteTimeout = 800
        $usb.Open()
        $partial = ''
        $idle = 0
        $valid = 0
        while ($usb.IsOpen) {
            $stage = 'write'
            $usb.Write('?')
            Start-Sleep -Milliseconds 100
            $stage = 'read'
            $partial += $usb.ReadExisting()
            $idle++
            while (($i = $partial.IndexOf([char]10)) -ge 0) {
                $line = $partial.Substring(0,$i).Trim()
                $partial = $partial.Substring($i+1)
                if ($line -match '^X=') {
                    $idle = 0
                    $valid++
                    if ($valid -ge 20) { $failures = 0 }
                    if ($line -match 'axis=0$' -and $valid % 20 -eq 1) {
                        [Console]::Error.WriteLine('ESP responding, axis not calibrated.')
                    }
                }
                [Console]::WriteLine($line)
            }
            if ($partial.Length -gt 1024) { $partial = '' }
            if ($idle -ge 40) { throw 'No ESP samples in 4 seconds' }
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
