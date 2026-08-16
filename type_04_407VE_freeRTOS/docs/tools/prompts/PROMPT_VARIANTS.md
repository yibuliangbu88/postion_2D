# 图像提示词备选

这几个提示词分别对应两张图：

- `hardware_connection.svg`
- `technical_logic.svg`

## 硬件连接图

- `hardware_connection_prompt_clean.txt`
  - 论文正文优先，最稳
- `hardware_connection_prompt_ppt.txt`
  - 答辩 PPT 风格，稍微好看一些
- `hardware_connection_prompt_minimal.txt`
  - 黑白打印或论文附图更稳

## 技术逻辑图

- `technical_logic_prompt_clean.txt`
  - 论文正文优先，结构最完整
- `technical_logic_prompt_ppt.txt`
  - 用于答辩汇报，层次更直观
- `technical_logic_prompt_minimal.txt`
  - 偏简洁、偏正式

## 推荐用法

硬件连接图：

```powershell
py .\generate_openai_image.py `
  --prompt-file .\prompts\hardware_connection_prompt_clean.txt `
  --output ..\generated_assets\hardware_connection_ai.png `
  --size 1536x1024 `
  --quality high
```

技术逻辑图：

```powershell
py .\generate_openai_image.py `
  --prompt-file .\prompts\technical_logic_prompt_clean.txt `
  --output ..\generated_assets\technical_logic_ai.png `
  --size 1536x1024 `
  --quality high
```

## 如果生成效果还不够稳

可以在原提示词最后追加这些约束句：

```text
Do not let any text overflow outside boxes.
Use larger Chinese fonts.
Keep all connector lines straight and non-overlapping.
Avoid dense labels and reduce unnecessary small annotations.
Make the layout symmetric and suitable for a thesis figure.
```
