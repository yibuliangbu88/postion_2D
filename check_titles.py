import re, sys

with open(r"C:\Users\X15\keil\example\postion\docs\毕业论文初稿.tex","r",encoding="utf-8") as f:
    text = f.read()

# Find all headings
pattern = r'\\(section|subsection|subsubsection)\{([^}]*(?:\{[^}]*\}[^}]*)*)\}'
matches = re.findall(pattern, text)

out_lines = [f"Total headings: {len(matches)}"]
for level, title in matches:
    cmds = re.findall(r'\\[a-zA-Z]+', title)
    status = " [HAS CMD]" if cmds else ""
    out_lines.append(f"  {level}: {title[:80]}{status}")

# Check multi-line \texttt
for idx, line in enumerate(text.split('\n'), 1):
    opens = line.count('{') - line.count('}')
    if '\\texttt' in line and not '}' in line.split('\\texttt',1)[1].split('}',1)[0] if '\\texttt' in line and '}' in line else False:
        out_lines.append(f"  WARN line {idx}: possible unclosed \\texttt")

with open(r"C:\Users\X15\keil\example\postion\check_result.txt","w",encoding="utf-8") as f:
    f.write("\n".join(out_lines))
