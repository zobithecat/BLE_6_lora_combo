"""The dashboard is one big inline <script>; a redeclared `const` anywhere in it
is a SyntaxError that blanks EVERY card, not just the new one (2026-09-21: the
distance matrix reused `mt`, already the mesh table's). Python cannot see that,
so hand the script to node's parser. Skips when node is not installed."""
import re
import shutil
import subprocess
import sys
import tempfile

import edged

html = next(v for v in vars(edged).values()
            if isinstance(v, str) and "<script>" in v and "</html>" in v)
js = "\n".join(re.findall(r"<script>(.*?)</script>", html, re.S))
if not shutil.which("node"):
    print("SKIP (no node)")
    sys.exit(0)
with tempfile.NamedTemporaryFile("w", suffix=".js", delete=False) as fh:
    fh.write(js)
r = subprocess.run(["node", "--check", fh.name], capture_output=True, text=True)
if r.returncode:
    print(r.stderr[:600])
    sys.exit(1)
print("OK")
