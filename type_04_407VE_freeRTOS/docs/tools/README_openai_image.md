# OpenAI Image 调用说明

这个目录提供一个直接可跑的 `gpt-image-2` 调用脚本，用来生成论文或 PPT 里的图。

## 1. 安装依赖

```powershell
py -m pip install openai
```

## 2. API Key 读取方式

脚本按下面顺序读取 API Key：

1. `--api-key`
2. 当前进程环境变量 `OPENAI_API_KEY`
3. `C:\Users\你的用户名\.codex\auth.json` 中的 `OPENAI_API_KEY`

如果你已经把 key 放进了 `Codex` 的 `auth.json`，通常不需要再改 VSCode，也不需要再设置系统环境变量。

如果只想当前终端临时生效，也可以这样用：

```powershell
$env:OPENAI_API_KEY="你的_API_KEY"
```

## 3. 生成硬件连接图

```powershell
py .\generate_openai_image.py `
  --prompt-file .\prompts\hardware_connection_prompt.txt `
  --output ..\generated_assets\hardware_connection_ai.png `
  --size 1536x1024 `
  --quality high
```

## 4. 生成整体技术逻辑图

```powershell
py .\generate_openai_image.py `
  --prompt-file .\prompts\technical_logic_prompt.txt `
  --output ..\generated_assets\technical_logic_ai.png `
  --size 1536x1024 `
  --quality high
```

## 5. 基于参考图重绘

```powershell
py .\generate_openai_image.py `
  --mode edit `
  --image ..\generated_assets\hardware_connection.svg `
  --prompt "Redraw this into a cleaner academic diagram with aligned boxes and Chinese labels." `
  --output ..\generated_assets\hardware_connection_redraw.png `
  --size 1536x1024 `
  --quality high
```

注意：
- 如果参考图是 `svg`，建议先转成 `png` 再送入编辑接口，兼容性更稳。
- 论文图建议先用 `1536x1024` 或 `2048x1152`。
- 这类结构图，prompt 里一定要明确写：`aligned boxes`、`all text inside boxes`、`academic diagram`。
- 如果你不想影响 VSCode 或系统全局环境，直接依赖 `C:\Users\X15\.codex\auth.json` 即可。

## 6. 生成“系统整体工作流程图”

提示词文件：

- `.\prompts\system_workflow_eight_stage_prompt.txt`

直接运行：

```powershell
.\generate_system_workflow_image.ps1
```

或者手动运行：

```powershell
py .\generate_openai_image.py `
  --prompt-file .\prompts\system_workflow_eight_stage_prompt.txt `
  --output ..\generated_assets\system_workflow_eight_stage_ai.png `
  --size 1536x1024 `
  --quality high
```
