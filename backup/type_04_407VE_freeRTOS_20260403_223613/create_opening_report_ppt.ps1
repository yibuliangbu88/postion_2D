$ErrorActionPreference = 'Stop'

Get-Process POWERPNT -ErrorAction SilentlyContinue | Stop-Process -Force

$root = Get-Location
$assetDir = Join-Path $root 'docs\ppt_assets'
$outPath = Join-Path $root 'docs\滕勇军_开题报告汇报PPT.pptx'

if (Test-Path $outPath) {
  Remove-Item $outPath -Force
}

function Add-Textbox($slide, [string]$text, [float]$left, [float]$top, [float]$width, [float]$height, [int]$fontSize = 20, [string]$fontName = '微软雅黑', [int]$fontColor = 16777215, [int]$bold = 0, [int]$align = 1) {
  $shape = $slide.Shapes.AddTextbox(1, $left, $top, $width, $height)
  $shape.TextFrame2.TextRange.Text = $text
  $shape.TextFrame2.TextRange.Font.Name = $fontName
  $shape.TextFrame2.TextRange.Font.Size = $fontSize
  $shape.TextFrame2.TextRange.Font.Bold = $bold
  $shape.TextFrame2.TextRange.Font.Fill.ForeColor.RGB = $fontColor
  $shape.TextFrame2.WordWrap = $true
  $shape.TextFrame2.AutoSize = 0
  $shape.TextFrame2.VerticalAnchor = 3
  $shape.TextFrame.TextRange.ParagraphFormat.Alignment = $align
  $shape.Line.Visible = 0
  return $shape
}

function Add-Rect($slide, [float]$left, [float]$top, [float]$width, [float]$height, [int]$fillColor, [int]$lineColor = 0, [int]$transparency = 0) {
  $shape = $slide.Shapes.AddShape(1, $left, $top, $width, $height)
  $shape.Fill.ForeColor.RGB = $fillColor
  $shape.Fill.Transparency = $transparency / 100.0
  if ($lineColor -eq 0) {
    $shape.Line.Visible = 0
  } else {
    $shape.Line.ForeColor.RGB = $lineColor
    $shape.Line.Weight = 1.2
  }
  return $shape
}

function Add-RoundRect($slide, [float]$left, [float]$top, [float]$width, [float]$height, [int]$fillColor, [int]$lineColor = 0) {
  $shape = $slide.Shapes.AddShape(5, $left, $top, $width, $height)
  $shape.Fill.ForeColor.RGB = $fillColor
  if ($lineColor -eq 0) {
    $shape.Line.Visible = 0
  } else {
    $shape.Line.ForeColor.RGB = $lineColor
    $shape.Line.Weight = 1
  }
  return $shape
}

function Add-PictureSafe($slide, [string]$path, [float]$left, [float]$top, [float]$width, [float]$height) {
  if (Test-Path $path) {
    return $slide.Shapes.AddPicture($path, $false, $true, $left, $top, $width, $height)
  }
  return $null
}

$ppt = New-Object -ComObject PowerPoint.Application
$ppt.Visible = -1
$pres = $null

try {
  $pres = $ppt.Presentations.Add()
  $pres.PageSetup.SlideSize = 15

  $designWidth = 960.0
  $designHeight = 540.0
  $scaleX = $pres.PageSetup.SlideWidth / $designWidth
  $scaleY = $pres.PageSetup.SlideHeight / $designHeight
  $scale = [Math]::Min($scaleX, $scaleY)

  function SX([double]$value) { return [single]($value * $scale) }
  function SY([double]$value) { return [single]($value * $scale) }
  function SF([double]$value) { return [int][Math]::Max(10, [Math]::Round($value * $scale)) }

  $bgDark = 3552822
  $bgLight = 15724527
  $ink = 1710618
  $accent = 12611584
  $accent2 = 1411467
  $muted = 7697781
  $white = 16777215
  $softBlue = 15132390
  $softOrange = 14807168
  $softGreen = 14540253

  $img1 = Join-Path $assetDir 'image2.svg'
  if (!(Test-Path $img1)) { $img1 = Join-Path $assetDir 'image1.png' }
  $img3 = Join-Path $assetDir 'image4.svg'
  if (!(Test-Path $img3)) { $img3 = Join-Path $assetDir 'image3.png' }
  $img5 = Join-Path $assetDir 'image6.svg'
  if (!(Test-Path $img5)) { $img5 = Join-Path $assetDir 'image5.png' }

  $s1 = $pres.Slides.Add(1, 12)
  $s1.FollowMasterBackground = 0
  $s1.Background.Fill.ForeColor.RGB = $bgDark
  Add-Rect $s1 (SX 28) (SY 28) (SX 900) (SY 18) $accent | Out-Null
  Add-Textbox $s1 '基于磁编码器与激光测距的机器人多模态惯性定位方法研究' (SX 56) (SY 112) (SX 820) (SY 90) (SF 28) '微软雅黑' $white 1 1 | Out-Null
  Add-Textbox $s1 '贵州大学本科毕业论文（设计）开题汇报' (SX 56) (SY 62) (SX 820) (SY 38) (SF 16) '微软雅黑' 14540253 0 1 | Out-Null
  Add-Textbox $s1 '学生：滕勇军    学号：2200170053    班级：物联221' (SX 110) (SY 262) (SX 700) (SY 26) (SF 16) '微软雅黑' 15132390 0 1 | Out-Null
  Add-Textbox $s1 '指导教师：吴丰呈    日期：2026年3月17日' (SX 160) (SY 295) (SX 600) (SY 24) (SF 16) '微软雅黑' 15132390 0 1 | Out-Null
  Add-RoundRect $s1 (SX 166) (SY 360) (SX 628) (SY 74) 8618883 0 | Out-Null
  Add-Textbox $s1 '汇报内容：研究背景与意义 / 国内外现状 / 技术路线 / 研究内容 / 进度安排 / 预期成果' (SX 186) (SY 381) (SX 590) (SY 34) (SF 17) '微软雅黑' $white 0 1 | Out-Null

  $s2 = $pres.Slides.Add(2, 12)
  $s2.FollowMasterBackground = 0
  $s2.Background.Fill.ForeColor.RGB = $white
  Add-Textbox $s2 '1 研究背景与课题意义' (SX 44) (SY 24) (SX 400) (SY 34) (SF 24) '微软雅黑' $ink 1 1 | Out-Null
  Add-Rect $s2 (SX 44) (SY 62) (SX 120) (SY 6) $accent | Out-Null
  Add-Textbox $s2 "• 轮式机器人在坡道、台阶边缘和低附着地面中易出现打滑与累计误差。`r• 单一编码器、IMU 和单点测距各有局限，需要多源信息互补。`r• 本课题采用磁编码器 + IMU + 激光测距的融合方案，提高复杂地形下定位鲁棒性。" (SX 52) (SY 104) (SX 330) (SY 182) (SF 17) '微软雅黑' $ink 0 1 | Out-Null
  Add-RoundRect $s2 (SX 52) (SY 318) (SX 100) (SY 62) $softOrange 0 | Out-Null
  Add-Textbox $s2 "打滑`r漂移" (SX 70) (SY 334) (SX 64) (SY 30) (SF 16) '微软雅黑' $ink 1 1 | Out-Null
  Add-RoundRect $s2 (SX 166) (SY 318) (SX 100) (SY 62) $softBlue 0 | Out-Null
  Add-Textbox $s2 "惯导`r误差" (SX 184) (SY 334) (SX 64) (SY 30) (SF 16) '微软雅黑' $ink 1 1 | Out-Null
  Add-RoundRect $s2 (SX 280) (SY 318) (SX 100) (SY 62) $softGreen 0 | Out-Null
  Add-Textbox $s2 "地形`r补偿" (SX 298) (SY 334) (SX 64) (SY 30) (SF 16) '微软雅黑' $ink 1 1 | Out-Null
  Add-PictureSafe $s2 $img1 (SX 420) (SY 88) (SX 500) (SY 300) | Out-Null
  Add-Textbox $s2 '系统总体结构图' (SX 595) (SY 398) (SX 150) (SY 20) (SF 13) '微软雅黑' $muted 0 1 | Out-Null

  $s3 = $pres.Slides.Add(3, 12)
  $s3.FollowMasterBackground = 0
  $s3.Background.Fill.ForeColor.RGB = $bgLight
  Add-Textbox $s3 '2 国内外研究现状与核心挑战' (SX 44) (SY 24) (SX 460) (SY 34) (SF 24) '微软雅黑' $ink 1 1 | Out-Null
  Add-Rect $s3 (SX 44) (SY 62) (SX 160) (SY 6) $accent2 | Out-Null
  Add-RoundRect $s3 (SX 48) (SY 104) (SX 260) (SY 248) 16184563 0 | Out-Null
  Add-Textbox $s3 '现有研究基础' (SX 68) (SY 126) (SX 220) (SY 24) (SF 18) '微软雅黑' $ink 1 1 | Out-Null
  Add-Textbox $s3 "• 轮式里程计成本低、实现简单，但易受地面附着变化影响。`r• IMU 能提供高频姿态与角速度信息，但长期存在零偏与漂移。`r• 激光、视觉等外部观测可提供约束，但对环境或算力要求更高。" (SX 68) (SY 160) (SX 210) (SY 150) (SF 16) '微软雅黑' $ink 0 1 | Out-Null
  Add-RoundRect $s3 (SX 334) (SY 104) (SX 260) (SY 248) 16380660 0 | Out-Null
  Add-Textbox $s3 '当前发展趋势' (SX 354) (SY 126) (SX 220) (SY 24) (SF 18) '微软雅黑' $ink 1 1 | Out-Null
  Add-Textbox $s3 "• 多传感器融合已成为移动机器人定位主流方向。`r• 算法从离线验证转向 RTOS 平台上的实时嵌入式实现。`r• 打滑检测、地形补偿、协议统一与可重复实验验证越来越重要。" (SX 354) (SY 160) (SX 210) (SY 150) (SF 16) '微软雅黑' $ink 0 1 | Out-Null
  Add-RoundRect $s3 (SX 620) (SY 104) (SX 260) (SY 248) 15724527 10027059 | Out-Null
  Add-Textbox $s3 '本课题面临的挑战' (SX 640) (SY 126) (SX 220) (SY 24) (SF 18) '微软雅黑' $ink 1 1 | Out-Null
  Add-Textbox $s3 "• 2ms 周期下的数据同步与状态快照读取`r• 编码器打滑与离地状态的可靠识别`r• IMU 航向约束与误差抑制`r• CAN / UART / USB 多通道调参与结果回传" (SX 640) (SY 160) (SX 210) (SY 150) (SF 16) '微软雅黑' $ink 0 1 | Out-Null
  Add-Textbox $s3 '结论：研究重点已从“能定位”转向“在复杂工况下稳定、可解释、可验证地定位”。' (SX 76) (SY 388) (SX 796) (SY 30) (SF 17) '微软雅黑' $accent2 1 1 | Out-Null

  $s4 = $pres.Slides.Add(4, 12)
  $s4.FollowMasterBackground = 0
  $s4.Background.Fill.ForeColor.RGB = $white
  Add-Textbox $s4 '3 技术路线与系统设计' (SX 44) (SY 24) (SX 360) (SY 34) (SF 24) '微软雅黑' $ink 1 1 | Out-Null
  Add-Rect $s4 (SX 44) (SY 62) (SX 132) (SY 6) $accent | Out-Null
  Add-Textbox $s4 "技术路线主线：需求分析 → 硬件接入 → 驱动封装 → FreeRTOS 调度 → 数据同步与标定 → 滑移检测与地形补偿 → 融合输出 → 实验验证" (SX 50) (SY 88) (SX 860) (SY 36) (SF 16) '微软雅黑' $ink 0 1 | Out-Null
  Add-PictureSafe $s4 $img3 (SX 70) (SY 128) (SX 820) (SY 336) | Out-Null
  Add-Textbox $s4 '图示重点体现了课题从数据采集、预处理、融合主线到结果发布的完整闭环。' (SX 120) (SY 476) (SX 720) (SY 22) (SF 13) '微软雅黑' $muted 0 1 | Out-Null

  $s5 = $pres.Slides.Add(5, 12)
  $s5.FollowMasterBackground = 0
  $s5.Background.Fill.ForeColor.RGB = $bgLight
  Add-Textbox $s5 '4 研究内容、实验方案与技术指标' (SX 44) (SY 24) (SX 520) (SY 34) (SF 24) '微软雅黑' $ink 1 1 | Out-Null
  Add-Rect $s5 (SX 44) (SY 62) (SX 190) (SY 6) $accent2 | Out-Null
  Add-PictureSafe $s5 $img5 (SX 42) (SY 96) (SX 430) (SY 294) | Out-Null
  Add-Textbox $s5 '任务数据流图' (SX 182) (SY 398) (SX 150) (SY 20) (SF 13) '微软雅黑' $muted 0 1 | Out-Null
  Add-Textbox $s5 "主要研究内容：`r• 传感器驱动与接口联调`r• 多任务采集、融合与通信框架设计`r• 滑移检测与地形补偿算法实现`r• 上位机联调与典型工况实验验证" (SX 468) (SY 102) (SX 386) (SY 122) (SF 16) '微软雅黑' $ink 0 1 | Out-Null
  Add-RoundRect $s5 (SX 468) (SY 242) (SX 176) (SY 70) 16184563 0 | Out-Null
  Add-Textbox $s5 '500Hz' (SX 525) (SY 256) (SX 62) (SY 24) (SF 24) '微软雅黑' $accent2 1 1 | Out-Null
  Add-Textbox $s5 '融合更新频率' (SX 501) (SY 286) (SX 112) (SY 18) (SF 13) '微软雅黑' $ink 0 1 | Out-Null
  Add-RoundRect $s5 (SX 664) (SY 242) (SX 176) (SY 70) 16380660 0 | Out-Null
  Add-Textbox $s5 '<20ms' (SX 716) (SY 256) (SX 70) (SY 24) (SF 24) '微软雅黑' $accent 1 1 | Out-Null
  Add-Textbox $s5 '系统定位延迟' (SX 700) (SY 286) (SX 108) (SY 18) (SF 13) '微软雅黑' $ink 0 1 | Out-Null
  Add-RoundRect $s5 (SX 468) (SY 326) (SX 176) (SY 70) 14540253 0 | Out-Null
  Add-Textbox $s5 '<=2%' (SX 526) (SY 340) (SX 60) (SY 24) (SF 24) '微软雅黑' 4378402 1 1 | Out-Null
  Add-Textbox $s5 '直线位置误差目标' (SX 491) (SY 370) (SX 130) (SY 18) (SF 13) '微软雅黑' $ink 0 1 | Out-Null
  Add-RoundRect $s5 (SX 664) (SY 326) (SX 176) (SY 70) 15724527 10027059 | Out-Null
  Add-Textbox $s5 '<100ms' (SX 710) (SY 340) (SX 82) (SY 24) (SF 24) '微软雅黑' $accent2 1 1 | Out-Null
  Add-Textbox $s5 '打滑检测响应时间' (SX 689) (SY 370) (SX 126) (SY 18) (SF 13) '微软雅黑' $ink 0 1 | Out-Null

  $s6 = $pres.Slides.Add(6, 12)
  $s6.FollowMasterBackground = 0
  $s6.Background.Fill.ForeColor.RGB = $white
  Add-Textbox $s6 '5 进度安排、当前进展与预期成果' (SX 44) (SY 24) (SX 520) (SY 34) (SF 24) '微软雅黑' $ink 1 1 | Out-Null
  Add-Rect $s6 (SX 44) (SY 62) (SX 150) (SY 6) $accent | Out-Null
  Add-RoundRect $s6 (SX 52) (SY 114) (SX 182) (SY 84) 16184563 0 | Out-Null
  Add-Textbox $s6 '阶段一' (SX 120) (SY 126) (SX 48) (SY 18) (SF 16) '微软雅黑' $ink 1 1 | Out-Null
  Add-Textbox $s6 "1-3周`r文献调研、现状梳理、完成开题报告" (SX 76) (SY 150) (SX 132) (SY 34) (SF 13) '微软雅黑' $ink 0 1 | Out-Null
  Add-RoundRect $s6 (SX 254) (SY 114) (SX 182) (SY 84) 16380660 0 | Out-Null
  Add-Textbox $s6 '阶段二' (SX 322) (SY 126) (SX 48) (SY 18) (SF 16) '微软雅黑' $ink 1 1 | Out-Null
  Add-Textbox $s6 "4-7周`r驱动联调、参数标定、稳定采集输出" (SX 278) (SY 150) (SX 134) (SY 34) (SF 13) '微软雅黑' $ink 0 1 | Out-Null
  Add-RoundRect $s6 (SX 456) (SY 114) (SX 182) (SY 84) 14540253 0 | Out-Null
  Add-Textbox $s6 '阶段三' (SX 524) (SY 126) (SX 48) (SY 18) (SF 16) '微软雅黑' $ink 1 1 | Out-Null
  Add-Textbox $s6 "8-11周`r融合优化、打滑检测、实验验证" (SX 482) (SY 150) (SX 132) (SY 34) (SF 13) '微软雅黑' $ink 0 1 | Out-Null
  Add-RoundRect $s6 (SX 658) (SY 114) (SX 182) (SY 84) 15724527 10027059 | Out-Null
  Add-Textbox $s6 '阶段四' (SX 726) (SY 126) (SX 48) (SY 18) (SF 16) '微软雅黑' $ink 1 1 | Out-Null
  Add-Textbox $s6 "12-14周`r论文撰写、修改定稿、准备答辩" (SX 684) (SY 150) (SX 132) (SY 34) (SF 13) '微软雅黑' $ink 0 1 | Out-Null
  Add-RoundRect $s6 (SX 72) (SY 236) (SX 388) (SY 88) $softBlue 0 | Out-Null
  Add-Textbox $s6 "当前进展：`r• 已完成机械结构设计`r• 已完成硬件设计`r• 已完成传感器驱动编写" (SX 92) (SY 252) (SX 350) (SY 56) (SF 16) '微软雅黑' $ink 0 1 | Out-Null
  Add-Textbox $s6 "预期成果：`r• 完成基于 STM32F407 + FreeRTOS 的多传感器融合定位系统设计`r• 形成技术路线、关键算法、实验验证与误差分析结果`r• 输出毕业论文、答辩 PPT 与系统联调资料" (SX 76) (SY 338) (SX 412) (SY 108) (SF 15) '微软雅黑' $ink 0 1 | Out-Null
  Add-RoundRect $s6 (SX 536) (SY 250) (SX 308) (SY 126) $bgDark 0 | Out-Null
  Add-Textbox $s6 '答辩汇报结束' (SX 594) (SY 278) (SX 190) (SY 26) (SF 24) '微软雅黑' $white 1 1 | Out-Null
  Add-Textbox $s6 '感谢老师指导，请批评指正' (SX 576) (SY 318) (SX 226) (SY 20) (SF 15) '微软雅黑' 15132390 0 1 | Out-Null

  $pres.SaveAs($outPath, 24)
  Write-Output ('OUTPUT=' + $outPath)
}
finally {
  if ($pres -ne $null) {
    $pres.Close()
    [void][Runtime.InteropServices.Marshal]::ReleaseComObject($pres)
  }
  $ppt.Quit()
  [void][Runtime.InteropServices.Marshal]::ReleaseComObject($ppt)
}
