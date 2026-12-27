"""把格式化的 .ino 压成“每个顶层代码块一行”的形式，便于在 Velxio 的 Monaco 编辑器中逐字输入
（Monaco 对跨行的大括号会自动补全，单行内的括号可被自动跳过，不会重复）。
用法：python compact.py xxx.ino  -> 输出 xxx.compact.txt"""
import re, sys, pathlib

def strip_comment(s):
    # 去掉 // 注释（本项目代码中字符串里不含 //）
    i = s.find('//')
    return s[:i].rstrip() if i >= 0 else s

src = pathlib.Path(sys.argv[1]).read_text(encoding='utf-8').splitlines()
out, buf, depth = [], [], 0
for line in src:
    s = line.strip()
    if depth == 0 and not buf:
        if s.startswith('//') or not s:
            continue                      # 顶层注释与空行不输入（保存在本地 .ino 中）
    code = strip_comment(s)
    if not code:
        continue
    d = code.count('{') - code.count('}')
    if depth == 0 and d == 0:
        out.append(code)
    else:
        buf.append(code)
        depth += d
        if depth == 0:
            out.append(' '.join(buf)); buf = []
txt = '\n'.join(out) + '\n'
p = pathlib.Path(sys.argv[1]).with_suffix('.compact.txt')
p.write_text(txt, encoding='utf-8')
print(txt)
