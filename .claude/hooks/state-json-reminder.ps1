$json = [Console]::In.ReadToEnd()
try { $data = $json | ConvertFrom-Json } catch { exit 0 }
$path = $data.tool_input.file_path
if (-not $path -or $path -notmatch 'project-tracker[\\/]state\.json$') { exit 0 }

$msg = 'Rappel : project-tracker/state.json vient d''etre modifie. Si le status d''une tache est passe a done, cree ou mets a jour une note courte dans documentations/notes/ (modele : 3.6-encodeur-cnc-shield.md) resumant ce qui a ete appris pour ce point.'
$out = @{ hookSpecificOutput = @{ hookEventName = 'PostToolUse'; additionalContext = $msg } } | ConvertTo-Json -Compress
Write-Output $out
