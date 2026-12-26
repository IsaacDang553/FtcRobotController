# Static local charts from derived tables only. No network or Python required.
$ErrorActionPreference='Stop'
function New-ScorePanel($heading,$file,$series,$field,$filter){
    $rows=Import-Csv (Join-Path $PSScriptRoot "results/$file.csv")
    if($filter){$rows=$rows | Where-Object { $_.method -in $filter }}
    $max=($rows | Measure-Object $field -Maximum).Maximum
    $bars=foreach($r in $rows){
        $name=[System.Net.WebUtility]::HtmlEncode($r.$series)
        $score=[double]$r.$field
        $width=[int](1000*$score/$max)/10
        $label=$score.ToString('0.000')
        $css=$width.ToString([Globalization.CultureInfo]::InvariantCulture)
        "<div><span>$name</span><aside><i style='width:$css%'></i></aside><b>$label</b></div>"
    }
    "<section><h2>$heading</h2>$($bars -join [Environment]::NewLine)</section>"
}
$blocks=@(
 New-ScorePanel 'Held-out spin-up / RPM' models method test_all @('historical','retrospective','base','quadratic','noIntercept')
 New-ScorePanel 'Simulated tracking / RPM' controllers policy paired_mean_rmse
 New-ScorePanel 'Breakaway proxy / duty' ramp_cv model rmse
 New-ScorePanel 'Desktop median / microseconds' controllers policy median_us
)
$page=@"
<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>FTC offline research</title>
<style>body{background:#f0f4f5;color:#163350;margin:5%;font:16px system-ui}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,430px),1fr));gap:20px}section{background:white;padding:24px;border-radius:12px}div{display:grid;grid-template-columns:150px 1fr 72px;align-items:center;margin:18px 0;font-size:14px}b{text-align:right;font-variant-numeric:tabular-nums}aside{background:#edf3f3}i{display:block;background:#14766e;height:14px}div:first-of-type i{background:#b85329}h2{font-size:18px}p{line-height:1.6;max-width:85ch}</style>
<header>FTC &nbsp; / &nbsp; OFFLINE RESEARCH &nbsp; / &nbsp; 31552803</header><h1>Model and controller comparisons</h1>
<p>Lower is better in each panel. Orange marks the first reference in each comparison. Each panel has its own scale.</p>
<main>$($blocks -join [Environment]::NewLine)</main>
<p>Spin-up uses two withheld V10.3.9 sessions before the transfer row. Tracking averages RMSE from 7 seconds across 144 shared simulations per policy. Breakaway uses 59 leave-one-session-out predictions. Runtime covers Python control computation only.</p>
<p>PI with disturbance estimation lowered mean simulated error by 6.9% but raised command variation by 25%. The near tie with RLS and small holdout limit the case for changing control.</p></html>
"@
Set-Content -LiteralPath (Join-Path $PSScriptRoot 'Comparison.html') -Value $page -Encoding UTF8
