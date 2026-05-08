import re
import os

tex_path = r"C:\Users\X15\keil\example\postion\docs\毕业论文初稿.tex"
with open(tex_path, 'r', encoding='utf-8') as f:
    text = f.read()

# Strip preamble (before \begin{document})
m = re.search(r'\\begin\{document\}', text)
if m:
    text = text[m.end():]
m = re.search(r'\\end\{document\}', text)
if m:
    text = text[:m.start()]

# Remove all LaTeX commands and their arguments recursively
for _ in range(10):
    before = text
    text = re.sub(r'\\(?:[a-zA-Z@]+)\s*(?:\[[^]]*\])?\s*\{[^}]*\}', '', text)
    text = re.sub(r'\\(?:[a-zA-Z@]+)\s*', '', text)
    if before == text:
        break

# Remove remaining special characters
text = re.sub(r'[{}[\]&]', '', text)
text = re.sub(r'\$\$[^$]*\$\$', '', text)
text = re.sub(r'\$[^$]*\$', '', text)
text = re.sub(r'\\\\', '', text)
text = re.sub(r'(?<!\\)%.*$', '', text, flags=re.MULTILINE)

# Count Chinese characters
cn = len(re.findall(r'[\u4e00-\u9fff]', text))
# Count Chinese punctuation
cn_punct = len(re.findall(r'[\u3000-\u303f\uff00-\uffef\u2018\u2019\u201c\u201d]', text))
# Count ASCII words  
en_words = len(re.findall(r'[a-zA-Z]+', text))

result = f"""中文字符数: {cn}
中文标点数: {cn_punct}
中文总计:   {cn + cn_punct}
英文单词数: {en_words}
"""
with open(r"C:\Users\X15\keil\example\postion\docs\char_count_result.txt", 'w', encoding='utf-8') as f:
    f.write(result)
