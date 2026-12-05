$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$version = '8.9'
$jdk = Get-ChildItem (Join-Path $env:ProgramFiles 'Eclipse Adoptium') -Directory -Filter 'jdk-17*' -ErrorAction SilentlyContinue | Sort-Object Name -Descending | Select-Object -First 1
if ($jdk) { $env:JAVA_HOME = $jdk.FullName }
if (-not $env:JAVA_HOME -or -not (Test-Path (Join-Path $env:JAVA_HOME 'bin\java.exe'))) { throw 'Set JAVA_HOME to JDK 17.' }
$env:Path = "$env:JAVA_HOME\bin;$env:Path"
$javaVersion = Get-Content (Join-Path $env:JAVA_HOME 'release') -Raw
if ($javaVersion -notmatch 'JAVA_VERSION="17(?:\.|")') { throw 'JDK 17 required. Set JAVA_HOME to its installation directory.' }
if (-not $env:ANDROID_HOME) {
    if ($env:ANDROID_SDK_ROOT) { $env:ANDROID_HOME = $env:ANDROID_SDK_ROOT }
    else { $env:ANDROID_HOME = Join-Path $env:LOCALAPPDATA 'Android\Sdk' }
}
if (-not (Test-Path (Join-Path $env:ANDROID_HOME 'platforms\android-35\android.jar'))) {
    throw 'Install Android SDK Platform 35 via Android Studio SDK Manager, then rerun.'
}
$cache = Join-Path $env:LOCALAPPDATA 'VL53L8Explorer\gradle'
$gradle = Join-Path $cache "gradle-$version\bin\gradle.bat"
if (-not (Test-Path $gradle)) {
    New-Item -ItemType Directory -Force $cache | Out-Null
    $url = "https://services.gradle.org/distributions/gradle-$version-bin.zip"
    $zip = Join-Path $cache "gradle-$version-bin.zip"
    Invoke-WebRequest -UseBasicParsing $url -OutFile $zip
    $hashContent = (Invoke-WebRequest -UseBasicParsing "$url.sha256").Content
    if ($hashContent -is [byte[]]) { $hashContent = [Text.Encoding]::ASCII.GetString($hashContent) }
    $expected = (($hashContent.ToString().Trim()) -split '\s+')[0]
    $actual = (Get-FileHash $zip -Algorithm SHA256).Hash
    if ($expected -notmatch '^[a-fA-F0-9]{64}$' -or $actual -ne $expected) { throw 'Gradle SHA256 verification failed.' }
    Expand-Archive -Path $zip -DestinationPath $cache -Force
    Remove-Item $zip
}
& $gradle --no-daemon "-Dorg.gradle.java.home=$env:JAVA_HOME" assembleDebug
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
Write-Host 'APK:'
Get-ChildItem 'build\outputs\apk\debug\*.apk' | Select-Object -ExpandProperty FullName
