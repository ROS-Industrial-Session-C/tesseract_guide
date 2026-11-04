#!/usr/bin/env python3
"""Render task_composer_plugins.yaml pipelines as Mermaid flowcharts.

Usage:
    scripts/pipeline_graph.py PLUGINS_YAML [--compact] [--all | Name ...]

A node with a `task:` key is another entry of `tasks.plugins` and is drawn as
a nested subgraph. Edges leaving a conditional node are drawn per destination
index: the first destination is the failure branch (dashed), the second the
success branch.

--compact drops the per-step failure edges (and the ErrorTask node when
nothing else reaches it), noting "any step fails: Error" in the subgraph
title instead, and omits class names.
"""

import itertools
import sys

import yaml


class Renderer:
    def __init__(self, tasks, compact):
        self.tasks = tasks
        self.compact = compact
        self.counter = itertools.count()
        self.lines = []

    def _label(self, name, cfg):
        cls = cfg.get('class', '')
        cls = cls[: -len('Factory')] if cls.endswith('Factory') else cls
        # Raster tasks plan through nested tasks named in their config.
        subs = {k: v['task'] for k, v in cfg.get('config', {}).items()
                if isinstance(v, dict) and 'task' in v}
        if subs:
            name += '<br/>' + ', '.join(f'{k}={t}' for k, t in subs.items())
        if self.compact or not cls or cls == name:
            return name
        return f'{name}<br/><i>{cls}</i>'

    def graph(self, task_name, title, indent):
        """Emit one subgraph; return its Mermaid id."""
        cfg = self.tasks[task_name].get('config', {})
        nodes = cfg.get('nodes', {})
        edges = []  # (src, dst, kind) with kind in fail / ok / plain
        for edge in cfg.get('edges', []):
            src = edge['source']
            branching = nodes[src].get('config', {}).get('conditional', False) and len(edge['destinations']) > 1
            for index, dst in enumerate(edge['destinations']):
                kind = ('fail' if index == 0 else 'ok') if branching else 'plain'
                edges.append((src, dst, kind))

        hidden = set()
        if self.compact:
            # Drop failure edges into ErrorTask, and ErrorTask itself if nothing else reaches it.
            is_err = lambda n: nodes[n].get('class') == 'ErrorTaskFactory'
            edges = [e for e in edges if not (e[2] == 'fail' and is_err(e[1]))]
            reached = {e[1] for e in edges}
            hidden = {n for n in nodes if is_err(n) and n not in reached}
            if hidden:
                title += ' (any step fails: Error)'

        sg = f'g{next(self.counter)}'
        pad = '    ' * indent
        self.lines.append(f'{pad}subgraph {sg}["{title}"]')
        ids = {}
        for name, node_cfg in nodes.items():
            if name in hidden:
                continue
            if 'task' in node_cfg:
                ids[name] = self.graph(node_cfg['task'], f'{name} = {node_cfg["task"]}', indent + 1)
            else:
                ids[name] = f'n{next(self.counter)}'
                self.lines.append(f'{pad}    {ids[name]}["{self._label(name, node_cfg)}"]')
        self.lines.append(f'{pad}end')

        arrows = {'fail': '-. fail .->', 'ok': '-- ok -->', 'plain': '-->'}
        for src, dst, kind in edges:
            self.lines.append(f'{pad}{ids[src]} {arrows[kind]} {ids[dst]}')
        return sg


def mermaid(name, tasks, compact=False):
    r = Renderer(tasks, compact)
    r.lines.append('flowchart ' + ('LR' if compact else 'TD'))
    r.graph(name, name, 1)
    return '\n'.join(r.lines)


def main(argv):
    args = [a for a in argv[1:] if a != '--compact']
    compact = '--compact' in argv
    if len(args) < 2:
        print(__doc__)
        return 2
    with open(args[0], encoding='utf-8') as f:
        tasks = yaml.safe_load(f)['task_composer_plugins']['tasks']['plugins']
    names = [n for n in tasks if n.endswith('Pipeline')] if args[1] == '--all' else args[1:]
    for name in names:
        print(f'## {name}\n\n```mermaid\n{mermaid(name, tasks, compact)}\n```\n')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
