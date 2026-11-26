#!/usr/bin/env python3
"""Automated BARR-C:2018 check of app_program/ (the team's code).

Two kinds of check:
  * AST checks (libclang, parsing each file with the real firmware compile
    flags taken from a build log): function length and exits, names and
    prefixes of variables/functions, casts, signed bit-fields, switch
    default, if/else-if chains, assignments in conditions, comma
    declarations, constant on the right of ==, short/long/float use.
  * Text checks: line width, tabs, CR-LF, braces on their own line, end of
    file comment, goto/continue, while(1), commented-out code markers.

These are heuristics: they find candidates, they do not prove conformance.
Rules that need human judgement (comment quality, naming meaning, 1.4.a
precedence, 3.2 alignment, 4.3.a one entity per file...) are not checked.

usage: barrc_check.py <repo root> <firmware build log> [--details N]
  The build log is the output of `make NET=lwip MQTT=1 ...` in build_make
  (it contains the exact compile command for every application file).
  Run once for the normal image and once for a clean TEST=1 build.
"""
import collections
import os
import re
import shlex
import sys

import clang.cindex as ci
from clang.cindex import CursorKind as K, TokenKind

ROOT = os.path.abspath(sys.argv[1])
LOG = sys.argv[2]
DETAILS = int(sys.argv[sys.argv.index('--details') + 1]) if '--details' in sys.argv else 8
APP = os.path.join(ROOT, 'app_program')
BUILD = os.path.join(ROOT, 'build_make')

RULES = collections.OrderedDict([
    ('1.2.a', 'Line longer than 80 characters'),
    ('1.3.a', 'if/else/for/while/do body without braces'),
    ('1.3.b', 'Brace not alone on its own line'),
    ('1.6.a', 'Cast without a Cast: comment on its line or the lines above'),
    ('1.7.c', 'goto used'),
    ('1.7.d', 'continue used (preferred practice)'),
    ('3.3.a', 'More than one statement on a line'),
    ('3.3.c', 'File does not end with an end-of-file comment'),
    ('3.5.a', 'Tab character'),
    ('3.6.a', 'CR-LF line ending'),
    ('4.2.a', 'Source file without a header of the same name'),
    ('4.2.b', 'Header without a matching include guard'),
    ('4.2.c', 'extern variable declared in a header (preferred practice)'),
    ('4.3.c', 'Source file does not include its own header'),
    ('4.3.f', 'Source file includes another source file'),
    ('5.2.b', 'short or long keyword'),
    ('5.2.c', 'Scalar char used for something other than a string'),
    ('5.3.a', 'Bit-field of a signed type'),
    ('5.4.a', 'float/double used'),
    ('6.1.d', 'Function name longer than 31 characters'),
    ('6.1.e', 'Function name with uppercase letters'),
    ('6.1.f', 'Macro name with lowercase letters'),
    ('6.2.a', 'Function longer than 100 lines'),
    ('6.2.c', 'Function with more than one return (preferred practice)'),
    ('6.2.d', 'Public function not declared in any header'),
    ('6.3.a', 'Function-like macro'),
    ('7.1.d', 'Variable name longer than 31 characters'),
    ('7.1.e', 'Variable name shorter than 3 characters'),
    ('7.1.f', 'Variable name with uppercase letters'),
    ('7.1.j', 'File-scope variable not starting with g'),
    ('7.1.k', 'Pointer variable/parameter not starting with p'),
    ('7.1.m', 'bool variable/parameter not starting with b'),
    ('8.1.a', 'Several variables in one declaration (comma)'),
    ('8.2.b', 'if/else nested deeper than two levels'),
    ('8.2.c', 'Assignment inside an if condition'),
    ('8.2.d', 'if ... else if chain without a final else'),
    ('8.3.b', 'switch without default'),
    ('8.4.c', 'Infinite loop not written as for (;;)'),
    ('8.5.b', 'abort/exit/setjmp/longjmp used'),
    ('8.6.a', 'Constant on the right of =='),
])
hits = collections.defaultdict(list)


_hit_keys = set()


_SRC_CACHE = {}


def cast_commented(path, ln):
    """True if a Cast: comment belongs to the statement holding line ln:
    on that line, or on the lines above it back to the end of the
    previous statement (a line ending in ; { or } outside a comment)."""
    if path not in _SRC_CACHE:
        _SRC_CACHE[path] = open(path, errors='replace').read().split('\n')
    src = _SRC_CACHE[path]
    idx = ln - 1
    if 'Cast' in src[idx]:
        return True
    idx -= 1
    in_comment = False
    while idx >= 0:
        text = src[idx].strip()
        if text.endswith('*/') and '/*' not in text:
            in_comment = True
        if 'Cast' in text:
            return True
        if text.startswith('/*'):
            in_comment = False
        elif not in_comment and not text.startswith('*') and \
                re.search(r'[;{}]\s*(/\*.*\*/)?$', text) and \
                not (text.startswith('for') and
                     text.count('(') > text.count(')')) and \
                not (text.endswith('{') and '=' in text and
                     not re.search(r'\b(if|while|for|switch)\b', text)):
            return False
        idx -= 1
    return False


def hit(rule, path, line, text=''):
    key = (rule, os.path.relpath(path, ROOT), line, text.strip()[:90])
    if key in _hit_keys:
        return
    _hit_keys.add(key)
    hits[rule].append(key[1:])


def app_files(ext):
    out = []
    for d, _, fs in os.walk(APP):
        out += [os.path.join(d, f) for f in fs if f.endswith(ext)]
    return sorted(out)


C_FILES, H_FILES = app_files('.c'), app_files('.h')


# ------------------------------------------------------------------ text
def strip_comments_and_strings(src):
    out, i, n = [], 0, len(src)
    while i < n:
        if src.startswith('/*', i):
            j = src.find('*/', i + 2)
            j = n if j < 0 else j + 2
            out.append(re.sub(r'[^\n]', ' ', src[i:j]))
            i = j
        elif src.startswith('//', i):
            j = src.find('\n', i)
            j = n if j < 0 else j
            out.append(' ' * (j - i))
            i = j
        elif src[i] in '"\'':
            q, j = src[i], i + 1
            while j < n and src[j] != q:
                j += 2 if src[j] == '\\' else 1
            out.append(q + ' ' * (j - i - 1) + q)
            i = j + 1
        else:
            out.append(src[i])
            i += 1
    return ''.join(out)


CTRL = re.compile(r'^\s*(?:\}\s*)?(if|else\s+if|for|while|switch)\s*\(')
for path in C_FILES + H_FILES:
    raw = open(path, 'rb').read()
    if b'\r\n' in raw:
        hit('3.6.a', path, 1, 'file uses CR-LF')
    src = raw.decode('utf-8', 'replace').replace('\r\n', '\n')
    lines = src.split('\n')
    code = strip_comments_and_strings(src).split('\n')
    for no, (ln, cl) in enumerate(zip(lines, code), 1):
        if len(ln) > 80:
            hit('1.2.a', path, no, ln)
        if '\t' in ln:
            hit('3.5.a', path, no, ln)
        s = cl.strip()
        if s.endswith('\\'):
            s = s[:-1].rstrip()
        if not s or s.startswith('#'):
            continue
        if re.search(r'\bgoto\b', s):
            hit('1.7.c', path, no, ln)
        if re.search(r'\bcontinue\s*;', s):
            hit('1.7.d', path, no, ln)
        if re.search(r'\bwhile\s*\(\s*(1|true|1U)\s*\)', s):
            hit('8.4.c', path, no, ln)
        if re.search(r'\b(abort|exit|setjmp|longjmp)\s*\(', s):
            hit('8.5.b', path, no, ln)
        # braces: "{" or "}" must be alone on its line (a "};" closing an
        # initialiser or typedef and "} name_t;" are accepted)
        if '{' in s and s != '{' and not re.match(r'^[^{]*=\s*\{', s) \
                and not s.startswith('typedef') and not re.match(r'^(struct|union|enum)\b', s):
            hit('1.3.b', path, no, ln)
        elif '}' in s and s != '}' and not re.match(r'^\}\s*[\w\s,\[\]]*;$', s) \
                and not re.match(r'^\}\s*while\s*\(', s) \
                and not re.match(r'^\}\s*;?$', s) and '{' not in s:
            hit('1.3.b', path, no, ln)
        # more than one statement on a line (for(;;) headers excluded)
        body = s
        mfor = re.search(r'\bfor\s*\(', body)
        if mfor:
            depth, k = 0, mfor.end() - 1
            while k < len(body):
                depth += (body[k] == '(') - (body[k] == ')')
                if depth == 0:
                    break
                k += 1
            body = body[:mfor.start()] + 'for()' + body[k + 1:]
            if depth > 0:
                body = body[:mfor.start()]
        if body.count(';') > 1:
            hit('3.3.a', path, no, ln)
        # unbraced control body: control line that does not end in "{" and is
        # not followed by a "{" line
        m = CTRL.match(s)
        if re.match(r'^\}\s*while\s*\(.*\)\s*;?$', s):
            m = None                              # end of a do ... while
        if m or re.match(r'^\s*(\}\s*)?else\s*$', s) or re.match(r'^\s*do\s*$', s):
            if s.endswith('{'):
                continue
            depth, j = 0, 0
            for ch in s:
                depth += (ch == '(') - (ch == ')')
            if depth > 0:
                continue                         # condition continues on next line
            nxt = next((code[k].strip().rstrip('\\').strip() for k in range(no, min(no + 3, len(code)))
                        if code[k].strip()), '')
            tail = s[s.rfind(')') + 1:].strip() if m else ''
            if (tail and tail not in ('{',) and not tail.startswith('/')) or \
               (not tail and nxt != '{' and not s.endswith(';')):
                if not (m and m.group(1) == 'while' and s.endswith(';')):   # do...while
                    hit('1.3.a', path, no, ln)
    last = [l for l in lines if l.strip()]
    if path.endswith('.c') and (not last or 'end of file' not in last[-1].lower()):
        hit('3.3.c', path, len(lines), last[-1] if last else '')

# ------------------------------------------------------------------ files
headers = {os.path.splitext(os.path.basename(h))[0] for h in H_FILES}
for c in C_FILES:
    root = os.path.splitext(os.path.basename(c))[0]
    source = open(c, encoding='utf-8').read()
    if root not in headers:
        hit('4.2.a', c, 1, root + '.h missing')
    elif not re.search(r'#include\s+"([^"]*/)?%s\.h"' % re.escape(root), source):
        hit('4.3.c', c, 1, 'does not #include "%s.h"' % root)
    for no, ln in enumerate(source.splitlines(), 1):
        if re.match(r'^\s*#\s*include\s+["<][^">]+\.c[">]', ln):
            hit('4.3.f', c, no, ln)
for h in H_FILES:
    source = open(h, encoding='utf-8').read()
    guard = re.match(r'\s*#\s*ifndef\s+([A-Za-z_]\w*)\s*\n\s*#\s*define\s+\1\b',
                     strip_comments_and_strings(source))
    if not guard:
        hit('4.2.b', h, 1, 'missing or mismatched #ifndef / #define')
    for no, ln in enumerate(source.splitlines(), 1):
        if re.match(r'^\s*(extern|IMPORT)\b(?!\s*"C").*[^)]\s*;\s*(/\*.*)?$', ln) and '(' not in ln:
            hit('4.2.c', h, no, ln)
        m = re.match(r'^\s*#\s*define\s+(\w+)(\()?', ln)
        if m:
            if re.search(r'[a-z]', m.group(1)):
                hit('6.1.f', h, no, ln)
            if m.group(2):
                hit('6.3.a', h, no, ln)
for c in C_FILES:
    for no, ln in enumerate(open(c).read().split('\n'), 1):
        m = re.match(r'^\s*#\s*define\s+(\w+)(\()?', ln)
        if m:
            if re.search(r'[a-z]', m.group(1)):
                hit('6.1.f', c, no, ln)
            if m.group(2):
                hit('6.3.a', c, no, ln)

# ------------------------------------------------------------------ AST
cmds = {}
for line in open(LOG, encoding='utf-8-sig', errors='replace'):
    m = re.search(r'arm-none-eabi-gcc(?:\.exe)? (.*?) -c -o "[^"]+" "(\.\./app_program/[^"]+\.c)"', line)
    if m:
        cmds[os.path.normcase(os.path.normpath(os.path.join(BUILD, m.group(2))))] = m.group(1)

missing = [os.path.relpath(path, ROOT) for path in C_FILES
           if os.path.normcase(path) not in cmds]
if missing:
    sys.exit('Build log lacks compiler commands for ' + ', '.join(missing))


def flags_for(path):
    keep = []
    for token in shlex.split(cmds[os.path.normcase(path)]):
        if token.startswith(('-I', '-D', '-std')):
            keep.append(token if not token.startswith('-I') or os.path.isabs(token[2:])
                        else '-I' + os.path.normpath(os.path.join(BUILD, token[2:])))
    return ['-target', 'thumbv6m-none-eabi', '-ffreestanding', '-Wno-everything'] + SYS_INC + keep


def _gcc_includes():
    import subprocess
    try:
        result = subprocess.run(
            ['arm-none-eabi-gcc', '-mcpu=cortex-m0plus', '-mthumb',
             '-E', '-v', '-x', 'c', '-'],
            input='', capture_output=True, text=True, check=True,
        )
    except (OSError, subprocess.CalledProcessError) as error:
        sys.exit(f'Cannot query arm-none-eabi-gcc include search paths: {error}')
    _, marker, search = result.stderr.partition('#include <...> search starts here:')
    paths = [path.strip() for path in search.split('End of search list.', 1)[0].splitlines()
             if os.path.isdir(path.strip())]
    if not marker or not paths:
        sys.exit('ARM compiler did not report its system include paths')
    return ['-isystem' + os.path.abspath(path) for path in paths]


SYS_INC = _gcc_includes()


index = ci.Index.create()
public_protos = set()
func_defs = []
SHORT_OK = set()


def in_app(cur):
    f = cur.location.file
    return f is not None and os.path.abspath(f.name).startswith(APP)


def line_text(cur):
    try:
        return open(cur.location.file.name).read().split('\n')[cur.location.line - 1]
    except Exception:
        return ''


seen = set()
decl_starts = {}
init_lines = set()


def walk(cur, fn, depth=0):
    fn(cur)
    for ch in cur.get_children():
        if ch.location.file is None or in_app(ch):
            walk(ch, fn, depth + 1)


def is_const_expr(c):
    c = unwrap(c)
    if c.kind == K.CXX_UNARY_EXPR:                       # sizeof / _Alignof
        return True
    if c.kind in (K.INTEGER_LITERAL, K.CHARACTER_LITERAL, K.FLOATING_LITERAL):
        return True
    if c.kind == K.DECL_REF_EXPR and c.referenced is not None and \
            c.referenced.kind == K.ENUM_CONSTANT_DECL:
        return True
    toks = [t.spelling for t in c.get_tokens()]
    return bool(toks) and all(re.fullmatch(r'[A-Z0-9_]+[UL]*|\(|\)|-|\(\w+\)|NULL', t) or t in ('(', ')', '-', 'u', 'U')
                              for t in toks) and any(re.fullmatch(r'[A-Z_][A-Z0-9_]*|\d+[UuLl]*', t) for t in toks)


def unwrap(c):
    while c.kind in (K.UNEXPOSED_EXPR, K.PAREN_EXPR, K.CSTYLE_CAST_EXPR) and list(c.get_children()):
        kids = [k for k in c.get_children() if k.kind != K.TYPE_REF]
        if not kids or c.kind == K.CSTYLE_CAST_EXPR and False:
            break
        c = kids[-1]
    return c


def binop(c):
    toks = list(c.get_tokens())
    kids = list(c.get_children())
    if len(kids) != 2:
        return None
    end0 = kids[0].extent.end.offset
    for t in toks:
        if t.extent.start.offset >= end0 and t.kind == TokenKind.PUNCTUATION:
            return t.spelling
    return None


def visit(cur):
    key = (cur.kind, cur.location.file.name if cur.location.file else '', cur.location.line,
           cur.location.column, cur.spelling)
    if key in seen:
        return
    seen.add(key)
    path = cur.location.file.name if cur.location.file else ''
    ln = cur.location.line
    k = cur.kind
    if k == K.FUNCTION_DECL:
        name = cur.spelling
        if cur.is_definition():
            func_defs.append(cur)
            if len(name) > 31:
                hit('6.1.d', path, ln, name)
            if re.search(r'[A-Z]', name):
                hit('6.1.e', path, ln, name)
        elif path.endswith('.h'):
            public_protos.add(name)
    if k in (K.VAR_DECL, K.PARM_DECL, K.FIELD_DECL):
        name = cur.spelling
        t = cur.type.get_canonical()
        tname = cur.type.spelling
        if k == K.FIELD_DECL and cur.is_bitfield() and t.kind in (
                ci.TypeKind.INT, ci.TypeKind.SHORT, ci.TypeKind.LONG, ci.TypeKind.SCHAR,
                ci.TypeKind.LONGLONG, ci.TypeKind.CHAR_S):
            hit('5.3.a', path, ln, line_text(cur))
        if re.search(r'\b(short|long)\b', tname) or re.search(r'\b(short|long)\b', line_text(cur).split('/*')[0]):
            if re.search(r'\b(short|long)\b', line_text(cur).split('/*')[0]):
                hit('5.2.b', path, ln, line_text(cur))
        if re.search(r'\b(float|double)\b', tname):
            hit('5.4.a', path, ln, line_text(cur))
        if t.kind in (ci.TypeKind.CHAR_S, ci.TypeKind.SCHAR, ci.TypeKind.CHAR_U) and \
                tname.replace('const ', '').strip() == 'char':
            hit('5.2.c', path, ln, line_text(cur))
        if k != K.FIELD_DECL and name:
            if len(name) > 31:
                hit('7.1.d', path, ln, name)
            if len(name) < 3:
                hit('7.1.e', path, ln, name)
            if re.search(r'[A-Z]', name):
                hit('7.1.f', path, ln, name)
            if t.kind == ci.TypeKind.POINTER and not re.match(r'^g?pp?_', name):
                hit('7.1.k', path, ln, '%s %s' % (tname, name))
            if t.kind == ci.TypeKind.BOOL and not re.match(r'^g?(pp?)?b_', name):
                hit('7.1.m', path, ln, '%s %s' % (tname, name))
            if k == K.VAR_DECL and cur.semantic_parent.kind == K.TRANSLATION_UNIT \
                    and not name.startswith('g'):
                hit('7.1.j', path, ln, '%s %s' % (tname, name))
    if k == K.DECL_STMT:
        decls = [c for c in cur.get_children() if c.kind == K.VAR_DECL]
        if len(decls) > 1:
            hit('8.1.a', path, ln, line_text(cur))
    if k == K.VAR_DECL and cur.location.file is not None:
        start = (path, cur.extent.start.offset)
        if start in decl_starts and decl_starts[start] != cur.spelling:
            hit('8.1.a', path, ln, line_text(cur))
        decl_starts.setdefault(start, cur.spelling)
    if k in (K.INIT_LIST_EXPR, K.COMPOUND_LITERAL_EXPR):
        for l in range(cur.extent.start.line, cur.extent.end.line + 1):
            init_lines.add((os.path.relpath(path, ROOT), l))
    if k == K.CSTYLE_CAST_EXPR:
        lt = line_text(cur)
        # only casts written on this line (not ones hidden inside a macro)
        if re.search(r'\(\s*(const\s+)?(volatile\s+)?[A-Za-z_]\w*(\s*\*)*\s*\)\s*[\w(&*-]', lt) \
                and '/*' not in lt and '//' not in lt:
            if not cast_commented(path, ln):
                hit('1.6.a', path, ln, lt)
    if k == K.SWITCH_STMT:
        has_default = False

        def find(c):
            nonlocal has_default
            if c.kind == K.DEFAULT_STMT:
                has_default = True
            if c.kind != K.SWITCH_STMT:
                for ch in c.get_children():
                    find(ch)
        for ch in cur.get_children():
            find(ch)
        if not has_default:
            hit('8.3.b', path, ln, line_text(cur))
    if k == K.IF_STMT:
        kids = list(cur.get_children())
        cond = kids[0] if kids else None
        if cond is not None:
            def has_assign(c):
                if c.kind in (K.BINARY_OPERATOR, K.COMPOUND_ASSIGNMENT_OPERATOR) and \
                        binop(c) in ('=', '+=', '-=', '|=', '&=', '^=', '*=', '/='):
                    return True
                if c.kind == K.CALL_EXPR:
                    return False
                return any(has_assign(ch) for ch in c.get_children())
            if has_assign(cond):
                hit('8.2.c', path, ln, line_text(cur))
        # else-if chain without final else: this if is the head of a chain
        parent_is_else_if = getattr(cur, '_is_elseif', False)
        if len(kids) == 3 and kids[2].kind == K.IF_STMT:
            node = kids[2]
            while True:
                nk = list(node.get_children())
                if len(nk) == 3 and nk[2].kind == K.IF_STMT:
                    node = nk[2]
                    continue
                if len(nk) < 3:
                    hit('8.2.d', path, ln, line_text(cur))
                break
    if k == K.BINARY_OPERATOR and binop(cur) == '==' and '_Static_assert' not in line_text(cur):
        a, b = list(cur.get_children())
        if is_const_expr(b) and not is_const_expr(a):
            hit('8.6.a', path, ln, line_text(cur))


def if_depth(cur, depth, path):
    for ch in cur.get_children():
        if ch.kind == K.IF_STMT:
            kids = list(ch.get_children())
            # an else-if continues the same level
            d = depth + 1
            if d > 2 and not getattr(ch, '_counted', False):
                hit('8.2.b', ch.location.file.name, ch.location.line, line_text(ch))
            for i, kc in enumerate(kids[1:], 1):
                if i == 2 and kc.kind == K.IF_STMT:
                    if_depth_else(kc, depth, path)
                else:
                    if_depth(kc, d, path)
        else:
            if_depth(ch, depth, path)


def if_depth_else(node, depth, path):
    kids = list(node.get_children())
    for i, kc in enumerate(kids[1:], 1):
        if i == 2 and kc.kind == K.IF_STMT:
            if_depth_else(kc, depth, path)
        else:
            if_depth(kc, depth + 1, path)


parse_errors = []
for c in C_FILES:
    tu = index.parse(c, args=flags_for(c))
    errors = [str(diagnostic) for diagnostic in tu.diagnostics
              if diagnostic.severity >= ci.Diagnostic.Error]
    if errors:
        parse_errors.append(os.path.relpath(c, ROOT) + ':\n  ' + '\n  '.join(errors))
    walk(tu.cursor, visit)

if parse_errors:
    sys.exit('BARR-C AST check incomplete due to parse errors:\n' + '\n'.join(parse_errors))

reported_fn = set()
for f in func_defs:
    path = f.location.file.name
    keyf = (path, f.spelling)
    if keyf in reported_fn:
        continue
    reported_fn.add(keyf)
    n = f.extent.end.line - f.extent.start.line + 1
    if n > 100:
        hit('6.2.a', path, f.location.line, '%s: %d lines' % (f.spelling, n))
    rets = []

    def count(c):
        if c.kind == K.RETURN_STMT:
            rets.append(c)
        for ch in c.get_children():
            count(ch)
    count(f)
    if len(rets) > 1:
        hit('6.2.c', path, f.location.line, '%s: %d returns' % (f.spelling, len(rets)))
    if f.linkage == ci.LinkageKind.EXTERNAL and f.spelling not in public_protos \
            and f.storage_class != ci.StorageClass.STATIC and path.endswith('.c'):
        hit('6.2.d', path, f.location.line, f.spelling)
    body = [ch for ch in f.get_children() if ch.kind == K.COMPOUND_STMT]
    if body:
        if_depth(body[0], 0, path)

# initialiser braces ({ ... } of an initialiser or compound literal) are not
# blocks: rule 1.3.b does not apply to them
hits['1.3.b'] = [h for h in hits.get('1.3.b', []) if (h[0], h[1]) not in init_lines]

# ------------------------------------------------------------------ report
nfiles = len(C_FILES) + len(H_FILES)
nlines = sum(len(open(p).read().split('\n')) for p in C_FILES + H_FILES)
print('BARR-C:2018 automated check of app_program/ (%d files, %d lines)' % (nfiles, nlines))
print(f'Parsed {len(C_FILES)} application translation units with build flags and no AST errors.')
print('Heuristic: counts are candidates to review, not a proof of (non-)conformance.\n')
print('%-6s %6s %6s  %s' % ('rule', 'hits', 'files', 'description'))
for r, d in RULES.items():
    h = hits.get(r, [])
    print('%-6s %6d %6d  %s' % (r, len(h), len({x[0] for x in h}), d))
print('\nTotal candidate findings: %d' % sum(len(v) for v in hits.values()))
print('\n=== Examples (first %d per rule) ===' % DETAILS)
for r in RULES:
    h = hits.get(r, [])
    if not h:
        continue
    print('\n[%s] %s' % (r, RULES[r]))
    for p, l, t in h[:DETAILS]:
        print('  %s:%d  %s' % (p, l, t))
if '--per-file' in sys.argv:
    print('\n=== Per file ===')
    per = collections.Counter(x[0] for v in hits.values() for x in v)
    for p, n in per.most_common():
        print('  %5d  %s' % (n, p))
