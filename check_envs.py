import re

with open(r"C:\Users\X15\keil\example\postion\docs\毕业论文初稿.tex","r",encoding="utf-8") as f:
    text = f.read()

begins = re.findall(r'\\begin\{([^}]+)\}', text)
ends = re.findall(r'\\end\{([^}]+)\}', text)

from collections import Counter
bc = Counter(begins)
ec = Counter(ends)

all_envs = set(list(bc.keys()) + list(ec.keys()))
for env in sorted(all_envs):
    b = bc.get(env, 0)
    e = ec.get(env, 0)
    if b != e:
        print(f"MISMATCH: {env}: begin={b} end={e}")
if all(bc.get(e, 0) == ec.get(e, 0) for e in all_envs):
    print("All environments balanced")
