"""Draw "which files, in which order" for every project guide, from the imports.

✍ = I write it in this guide, 📦 = copied (helper or node). Each file only needs
the files above it. Rewrites the part between the two markers in projectNN.md.

    python3 misc/make_build_order.py
"""
import ast
import re
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
START, END = '<!-- build-order -->', '<!-- /build-order -->'


def first_line(path):
    doc = ast.get_docstring(ast.parse(path.read_text())) or ''
    line = re.split(r'(?<=\w)[.] ', doc.split('\n')[0])[0].rstrip('.')
    if len(line) > 55:
        line = line[:55].rsplit(' ', 1)[0] + ' …'
    return line


def imports(path, names):
    found = re.findall(r'(?:from|import) my_robot\.(\w+)', path.read_text())
    return {n for n in found if n in names}


def closure(start, needs):
    seen, todo = set(), list(start)
    while todo:
        n = todo.pop()
        if n not in seen:
            seen.add(n)
            todo += needs[n]
    return seen


def chart(guide):
    package = next(guide.parent.glob('ws*_solution/src/my_robot'))
    code = package / 'my_robot'
    files = {p.stem: p for p in code.glob('*.py') if p.stem != '__init__'}
    needs = {n: imports(p, files) for n, p in files.items()}
    write = [m for m in re.findall(r'Create `(?:[\w/]*/)?(\w+)\.py`', guide.read_text())
             if m in files]
    if not write:
        return None
    setup = (package / 'setup.py').read_text()
    entry = dict((m, n) for n, m in re.findall(r"'(\w+) = my_robot\.(\w+):main'", setup))
    # the nodes of this step: they use one of my files
    nodes = [m for m in entry if closure([m], needs) & set(write)]
    shown = closure(write + nodes, needs)
    level = {}

    def depth(n):
        if n not in level:
            level[n] = 1 + max((depth(d) for d in needs[n] if d in shown), default=-1)
        return level[n]

    for n in shown:
        depth(n)
    width = max(len(n) for n in shown) + 3
    out = []
    for lv in range(max(level.values()) + 1):
        row = sorted((n for n in shown if level[n] == lv),
                     key=lambda n: (n not in write, n in nodes, n))
        if out:
            out.append(' ' * 6 + '▼')
        for n in row:
            mark = '✍ ' if n in write else '📦'
            out.append(f' {mark} {n + ".py":<{width}} {first_line(files[n])}')
    out.append(' ' * 6 + '▼')
    out += [f'    ros2 run my_robot {entry[n]}' for n in nodes] or ['    the launch file']
    tests = sorted(p.name for p in (package / 'test').glob('test_*.py')
                   if any(f'my_robot.{w}' in p.read_text() for w in write))
    return '\n'.join(out), tests


def main():
    for guide in sorted(REPO.glob('[0-9][0-9]_*/4_project/project[0-9][0-9].md')):
        made = chart(guide)
        if made is None:
            print(f'{guide.parent.parent.name}: no "Create" lines, skipped')
            continue
        lines, tests = made
        check = f'\nCheck each ✍ file before the next: `pytest test/{"`, `pytest test/".join(tests)}`.\n' \
            if tests else ''
        block = (f'{START}\n## Build it by hand: which files, in which order\n\n'
                 'Start at the top. Each file only needs the files above it. '
                 '✍ = I write it, 📦 = copied in step 1 (I can read it, but don\'t have to).\n\n'
                 f'```text\n{lines}\n```\n{check}{END}')
        text = guide.read_text()
        if START in text:
            text = re.sub(re.escape(START) + '.*?' + re.escape(END), lambda _: block,
                          text, flags=re.S)
        else:
            text = re.sub(r'^## Step 1\b', lambda m: block + '\n\n' + m.group(0), text,
                          count=1, flags=re.M)
        guide.write_text(text)
        print(f'{guide.parent.parent.name}: done')


if __name__ == '__main__':
    main()
