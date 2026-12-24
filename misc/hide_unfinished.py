"""Git clean filter: on my computer every link works; on GitHub, links to unfinished steps
become plain text, because those folders are not there.

A step is unfinished while its folder is listed in .gitignore (a line like /02_bayes_filter/).
Set up once:  git config filter.unfinished.clean "python3 misc/hide_unfinished.py %f"
.gitattributes then runs it on every .md file at `git add`. The files on disk never change.
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
hidden = {line.strip().strip('/') for line in open(os.path.join(ROOT, '.gitignore'))
          if re.fullmatch(r'/\d\d_[^/*]+/', line.strip())}
here = os.path.dirname(sys.argv[1]) if len(sys.argv) > 1 else ''


def unlink(match):
    text, target = match.group(1), match.group(2)
    if target.startswith(('http', '#', 'mailto')):
        return match.group(0)
    path = os.path.normpath(os.path.join(here, target.split('#')[0]))
    return text if path.split(os.sep)[0] in hidden else match.group(0)


# [text](target), but not images ![text](target)
sys.stdout.write(re.sub(r'(?<!!)\[([^\]]*)\]\(([^)\s]+)\)', unlink, sys.stdin.read()))
