# pack.ps1 - package the extension as pico-ecat-plc-<version>.vsix (no Node or vsce needed).
#   powershell -ExecutionPolicy Bypass -File tools\vscode-extension\pack.ps1 [-Install]
param([switch]$Install)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.IO.Compression, System.IO.Compression.FileSystem

$pkg = Get-Content (Join-Path $PSScriptRoot 'package.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$vsix = Join-Path $PSScriptRoot "$($pkg.name)-$($pkg.version).vsix"
$esc = { param($s) [Security.SecurityElement]::Escape($s) }

$types = '<?xml version="1.0" encoding="utf-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension=".json" ContentType="application/json"/><Default Extension=".js" ContentType="application/javascript"/><Default Extension=".svg" ContentType="image/svg+xml"/><Default Extension=".md" ContentType="text/markdown"/><Default Extension=".vsixmanifest" ContentType="text/xml"/></Types>'
$manifest = @"
<?xml version="1.0" encoding="utf-8"?>
<PackageManifest Version="2.0.0" xmlns="http://schemas.microsoft.com/developer/vsx-schema/2011">
  <Metadata>
    <Identity Language="en-US" Id="$($pkg.name)" Version="$($pkg.version)" Publisher="$($pkg.publisher)"/>
    <DisplayName>$(& $esc $pkg.displayName)</DisplayName>
    <Description xml:space="preserve">$(& $esc $pkg.description)</Description>
    <Properties><Property Id="Microsoft.VisualStudio.Code.Engine" Value="$(& $esc $pkg.engines.vscode)"/></Properties>
  </Metadata>
  <Installation><InstallationTarget Id="Microsoft.VisualStudio.Code"/></Installation>
  <Dependencies/>
  <Assets><Asset Type="Microsoft.VisualStudio.Code.Manifest" Path="extension/package.json" Addressable="true"/></Assets>
</PackageManifest>
"@

if (Test-Path $vsix) { Remove-Item $vsix }
$zip = [IO.Compression.ZipFile]::Open($vsix, 'Create')
try {
    foreach ($e in @(@('[Content_Types].xml', $types), @('extension.vsixmanifest', $manifest))) {
        $w = New-Object IO.StreamWriter($zip.CreateEntry($e[0]).Open(), (New-Object Text.UTF8Encoding $false))
        $w.Write($e[1]); $w.Dispose()
    }
    foreach ($f in 'package.json', 'extension.js', 'icon.svg', 'README.md') {
        [void][IO.Compression.ZipFileExtensions]::CreateEntryFromFile($zip, (Join-Path $PSScriptRoot $f), "extension/$f")
    }
} finally { $zip.Dispose() }
Write-Output "created: $vsix"

if ($Install) {
    & "$env:LOCALAPPDATA\Programs\Microsoft VS Code\bin\code.cmd" --install-extension $vsix --force
    if ($LASTEXITCODE -ne 0) { throw 'installation failed' }
}
