with open(r"C:\Users\X15\keil\example\postion\docs\毕业论文初稿.tex", "r", encoding="utf-8") as f:
    lines = f.readlines()

depth = 0
for i, line in enumerate(lines, 1):
    for j, ch in enumerate(line):
        if ch == '{':
            depth += 1
        elif ch == '}':
            depth -= 1
            if depth < 0:
                print(f"NEGATIVE at line {i} col {j}: {line.strip()[:80]}")
                depth = 0

print(f"Final depth: {depth}")
if depth != 0:
    print("UNBALANCED BRACES!")
