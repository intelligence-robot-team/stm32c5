"use strict";
// 行为对比：去掉注释和空白后，按代码记号（token）比较“改动前”与“当前”的 C 源文件。
//
// 用法（在工程根目录执行）：
//   node .agents/skills/embedded-coding-standard/scripts/check-behavior.js <目录或 .c/.h 文件> [选项]
//
// 选项：
//   --base <git 引用>   改动前的版本，默认 HEAD
//   --rename <旧>=<新>  整词改名，比较前先把改动前版本里的旧名换成新名；可重复
//   --skip <目录名>     要跳过的子目录名；可重复，默认跳过 6_middleware 和 build
//   --strict            按出现顺序比较（默认忽略顺序，只比较记号及其出现次数）
//   --max <条数>        每个文件最多显示多少条差异，默认 40
//   --combined          合并模式：把目录下所有文件（含新增、删除的）的记号合在一起与基准版本比较，
//                       适合代码在文件之间搬动的场合；此时不再逐文件输出
//   --ignore-includes   忽略 #include 行（拆分、合并文件时 include 必然变化，可用来减少噪声）
//
// 退出码：0 没有差异；1 存在差异；2 参数或 git 错误。本脚本只读取文件，不修改任何内容。
// 注意：默认模式忽略顺序，所以发现不了“语句被调换”这类改动；需要时加 --strict。

const { execFileSync } = require("child_process");
const fs = require("fs");
const path = require("path");

const DEFAULT_SKIP = ["6_middleware", "build"];
const TOKEN = /[A-Za-z_]\w*|0[xX][0-9A-Fa-f]+|\d+\.?\d*(?:[eE][+-]?\d+)?[fFuUlL]*|\S/g;

function usage(message) {
    console.error(message ? `错误：${message}` : "");
    console.error("用法：node scripts/check-behavior.js <目录或文件> [--base <git 引用>] [--rename <旧>=<新>] [--skip <目录名>] [--strict] [--combined] [--ignore-includes] [--max <条数>]");
    process.exit(2);
}

function parseArgs(argv) {
    const opt = {
        dir: "",
        base: "HEAD",
        renames: [],
        skip: DEFAULT_SKIP.slice(),
        strict: false,
        combined: false,
        ignoreIncludes: false,
        max: 40,
    };
    for (let i = 0; i < argv.length; i++) {
        const key = argv[i];
        if (!key.startsWith("--") && !opt.dir) {
            opt.dir = key;
            continue;
        }
        const needValue = ["--base", "--rename", "--skip", "--max"].includes(key);
        const flags = {
            "--strict": "strict",
            "--combined": "combined",
            "--ignore-includes": "ignoreIncludes",
        };
        if (!needValue && !(key in flags)) usage(`未知参数：${key}`);
        if (key in flags) {
            opt[flags[key]] = true;
            continue;
        }
        const value = argv[++i];
        if (value === undefined) usage(`${key} 缺少取值`);
        if (key === "--base") opt.base = value;
        else if (key === "--skip") opt.skip.push(value);
        else if (key === "--max") opt.max = Number(value);
        else {
            const eq = value.indexOf("=");
            if (eq <= 0 || eq === value.length - 1) usage(`--rename 应写成 旧名=新名：${value}`);
            opt.renames.push([value.slice(0, eq), value.slice(eq + 1)]);
        }
    }
    if (!opt.dir) usage("缺少要检查的目录");
    if (!Number.isInteger(opt.max) || opt.max < 1) usage("--max 必须是正整数");
    return opt;
}

// 去掉注释，字符串和字符字面量里的内容原样保留，避免其中的 /* 或 // 被当成注释
function stripComments(source) {
    let out = "";
    let i = 0;
    while (i < source.length) {
        const two = source.slice(i, i + 2);
        const ch = source[i];
        if (two === "/*") {
            const end = source.indexOf("*/", i + 2);
            out += " ";
            i = end < 0 ? source.length : end + 2;
        } else if (two === "//") {
            const end = source.indexOf("\n", i);
            i = end < 0 ? source.length : end;
        } else if (ch === '"' || ch === "'") {
            let j = i + 1;
            while (j < source.length && source[j] !== ch) {
                j += source[j] === "\\" ? 2 : 1;
            }
            out += source.slice(i, Math.min(j + 1, source.length));
            i = Math.min(j + 1, source.length);
        } else {
            out += ch;
            i++;
        }
    }
    return out;
}

function renameAll(source, renames) {
    let text = source;
    for (const [from, to] of renames) {
        text = text.replace(new RegExp(`(?<![A-Za-z0-9_])${from}(?![A-Za-z0-9_])`, "g"), to);
    }
    return text;
}

function tokensOf(source, ignoreIncludes) {
    const text = ignoreIncludes
        ? stripComments(source).replace(/^\s*#\s*include\b[^\n]*/gm, " ")
        : stripComments(source);
    return text.match(TOKEN) || [];
}

function listFiles(root, skip) {
    const found = [];
    const walk = (dir) => {
        for (const entry of fs.readdirSync(dir, { withFileTypes: true })) {
            if (entry.isDirectory()) {
                if (!skip.includes(entry.name) && entry.name !== ".git") walk(path.join(dir, entry.name));
            } else if (/\.(c|h)$/i.test(entry.name)) {
                found.push(path.join(dir, entry.name));
            }
        }
    };
    walk(root);
    return found.sort();
}

// 忽略顺序：统计两边记号的出现次数，只输出次数不相等的部分
function diffUnordered(baseTokens, curTokens) {
    const count = new Map();
    for (const t of baseTokens) count.set(t, (count.get(t) || 0) - 1);
    for (const t of curTokens) count.set(t, (count.get(t) || 0) + 1);
    const out = [];
    for (const [t, n] of count) {
        if (n < 0) out.push(...Array(-n).fill(`-${t}`));
        else if (n > 0) out.push(...Array(n).fill(`+${t}`));
    }
    return out.sort();
}

// 按顺序：逐个位置比较，报告第一处对不上的位置和前后各几个记号
function diffOrdered(baseTokens, curTokens) {
    const context = 4;
    let i = 0;
    while (i < baseTokens.length && i < curTokens.length && baseTokens[i] === curTokens[i]) i++;
    if (i === baseTokens.length && i === curTokens.length) return [];
    const before = baseTokens.slice(Math.max(0, i - context), i).join(" ");
    const after = curTokens.slice(i, i + context).join(" ");
    return [
        `第 ${i + 1} 个记号起不同`,
        `(前文 …${before})`,
        `-改动前：${baseTokens.slice(i, i + context).join(" ")}`,
        `+当前：${after}`,
        `记号数 改动前 ${baseTokens.length} / 当前 ${curTokens.length}`,
    ];
}

function git(args, cwd) {
    return execFileSync("git", args, { cwd, encoding: "utf8", stdio: ["ignore", "pipe", "pipe"] });
}

// 基准版本里指定文件是否存在
function baseExists(repo, base, rel) {
    try {
        git(["cat-file", "-e", `${base}:${rel}`], repo);
        return true;
    } catch {
        return false;
    }
}

// 基准版本中位于 relDir 下的 .c/.h 文件（相对仓库根的路径，使用 /）。
// skip 只作用于 relDir 内部的子目录，目标目录自身的名字不参与判断。
function basePathList(repo, base, relDir, skip) {
    const spec = relDir ? ["--", relDir] : [];
    const depth = relDir ? relDir.split("/").length : 0;
    return git(["ls-tree", "-r", "--name-only", base, ...spec], repo)
        .split("\n")
        .map((s) => s.trim())
        .filter(
            (rel) =>
                /\.(c|h)$/i.test(rel) &&
                !rel
                    .split("/")
                    .slice(depth, -1)
                    .some((seg) => skip.includes(seg))
        )
        .sort();
}

// 合并模式：所有文件的记号合在一起比较，代码在文件之间搬动不会被当成差异
function runCombined(repo, opt, target, isDir) {
    const relOf = (f) => path.relative(repo, f).split(path.sep).join("/");
    const curFiles = (isDir ? listFiles(target, opt.skip) : [target]).map(relOf);
    const baseFiles = isDir
        ? basePathList(repo, opt.base, relOf(target), opt.skip)
        : curFiles.filter((rel) => baseExists(repo, opt.base, rel));
    const curSet = new Set(curFiles);
    const baseSet = new Set(baseFiles);
    const all = [...new Set([...baseFiles, ...curFiles])].sort();

    let baseTokens = [];
    let curTokens = [];
    for (const rel of all) {
        if (baseSet.has(rel)) {
            const text = renameAll(git(["show", `${opt.base}:${rel}`], repo), opt.renames);
            baseTokens = baseTokens.concat(tokensOf(text, opt.ignoreIncludes));
        }
        if (curSet.has(rel)) {
            curTokens = curTokens.concat(tokensOf(fs.readFileSync(path.join(repo, rel), "utf8"), opt.ignoreIncludes));
        }
    }

    for (const rel of all.filter((rel) => baseSet.has(rel) && !curSet.has(rel))) console.log(`已删除  ${rel}`);
    for (const rel of all.filter((rel) => curSet.has(rel) && !baseSet.has(rel))) console.log(`新增  ${rel}`);
    console.log(`\n合并范围：基准 ${baseFiles.length} 个文件，当前 ${curFiles.length} 个文件。`);
    const diff = opt.strict ? diffOrdered(baseTokens, curTokens) : diffUnordered(baseTokens, curTokens);
    const label = `合并模式（${opt.strict ? "按顺序" : "忽略顺序"}${opt.ignoreIncludes ? "，忽略 include" : ""}）`;
    if (diff.length === 0) {
        console.log(`对比基准 ${opt.base}，${label}：没有差异。`);
        process.exit(0);
    }
    const summary = new Map();
    for (const d of diff) summary.set(d, (summary.get(d) || 0) + 1);
    const shown = [...summary].slice(0, opt.max).map(([d, n]) => `${d}×${n}`).join("  ");
    console.log(`对比基准 ${opt.base}，${label}：共 ${diff.length} 条差异。`);
    console.log(`      ${shown}${summary.size > opt.max ? `  …另有 ${summary.size - opt.max} 种` : ""}`);
    process.exit(1);
}

function main() {
    const opt = parseArgs(process.argv.slice(2));
    let repo;
    try {
        repo = git(["rev-parse", "--show-toplevel"], process.cwd()).trim();
    } catch {
        usage("当前目录不在 git 仓库里");
    }
    const target = path.resolve(opt.dir);
    const relDir = path.relative(repo, target);
    if (relDir.startsWith("..") || !fs.existsSync(target)) {
        usage(`目录或文件不存在，或不在仓库内：${opt.dir}`);
    }

    let changed = 0;
    let same = 0;
    const notes = [];
    const isDir = fs.statSync(target).isDirectory();
    if (opt.combined) runCombined(repo, opt, target, isDir);
    for (const file of isDir ? listFiles(target, opt.skip) : [target]) {
        const rel = path.relative(repo, file).split(path.sep).join("/");
        const cur = fs.readFileSync(file, "utf8");
        let base;
        try {
            base = git(["show", `${opt.base}:${rel}`], repo);
        } catch {
            notes.push(`新增  ${rel}`);
            changed++;
            continue;
        }
        const baseTokens = tokensOf(renameAll(base, opt.renames), opt.ignoreIncludes);
        const curTokens = tokensOf(cur, opt.ignoreIncludes);
        const diff = (opt.strict ? diffOrdered(baseTokens, curTokens) : diffUnordered(baseTokens, curTokens));
        if (diff.length === 0) {
            same++;
            continue;
        }
        changed++;
        const summary = new Map();
        for (const d of diff) summary.set(d, (summary.get(d) || 0) + 1);
        const shown = [...summary].slice(0, opt.max).map(([d, n]) => `${d}×${n}`).join("  ");
        console.log(`差异  ${rel}  (${diff.length} 条)`);
        console.log(`      ${shown}${summary.size > opt.max ? `  …另有 ${summary.size - opt.max} 种` : ""}`);
    }

    for (const line of notes) console.log(line);
    console.log(`\n对比基准 ${opt.base}，模式 ${opt.strict ? "按顺序" : "忽略顺序"}：一致 ${same} 个，有差异 ${changed} 个。`);
    process.exit(changed === 0 ? 0 : 1);
}

main();
