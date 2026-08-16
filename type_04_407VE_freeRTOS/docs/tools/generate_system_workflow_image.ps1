$OutputPath = "..\\generated_assets\\system_workflow_eight_stage_ai.png"
$PromptFile = ".\\prompts\\system_workflow_eight_stage_prompt.txt"

if (-not $env:OPENAI_API_KEY) {
    Write-Error "OPENAI_API_KEY is not set."
    exit 1
}

py .\generate_openai_image.py `
  --prompt-file $PromptFile `
  --output $OutputPath `
  --size 1536x1024 `
  --quality high
