import os, glob

docs = r"C:\Users\X15\keil\example\postion\docs"
exts = [".aux", ".toc", ".out", ".log", ".synctex.gz"]
for ext in exts:
    for f in glob.glob(os.path.join(docs, "毕业论文初稿" + ext)):
        os.remove(f)
        print(f"Deleted: {f}")

print("Done")
