import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import MagicString from 'magic-string';
import filesize from 'rollup-plugin-filesize';

function stripDebug() {
    const re = /\bassert\s*\((?:[^()]*|\((?:[^()]*|\([^()]*\))*\))*\)\s*;?/g;
    return {
        name: 'strip-debug',
        transform(code, id) {
            if (!id.endsWith('.ts') && !id.endsWith('.js')) return null;
            if (!code.includes('assert(')) return null;
            // Remove each `assert(...)` via magic-string so we hand back a real
            // source map (original → stripped). Returning `map: null` here would
            // break the chain and rollup could not compose back to the original.
            const s = new MagicString(code);
            re.lastIndex = 0;
            for (let m = re.exec(code); m !== null; m = re.exec(code)) {
                s.remove(m.index, m.index + m[0].length);
            }
            return { code: s.toString(), map: s.generateMap({ hires: true }) };
        },
    };
}

const index = resolve('src/index.ts');

/** the modules that index.ts exports as a namespace, such as './shapes/box' */
const namespaces = Array.from(readFileSync(index, 'utf8').matchAll(/^export \* as \w+ from '(\.\/.+)';$/gm), (match) => match[1]);

/**
 * Bundled into one file, a namespace is an object with a getter for every export of its module, and a bundler that meets
 * `box.create` there keeps the whole object. So each namespace is a module of its own in the build, which only passes on
 * what the shared file has, and index.js exports it with `import * as`: that one a bundler can look through.
 */
function namespaceModules() {
    return {
        name: 'namespace-modules',
        resolveId(source, importer) {
            return importer === index && namespaces.includes(source) ? { id: `${source}.js`, external: true } : null;
        },
    };
}

export default [
    {
        input: { index, ...Object.fromEntries(namespaces.map((path) => [path.slice(2), resolve('src', `${path}.ts`)])) },
        external: [],
        output: [
            {
                dir: 'dist',
                format: 'es',
                sourcemap: true,
                exports: 'named',
                entryFileNames: '[name].js',
                chunkFileNames: '[name].js',
                // all the code in one file, where enum members are inlined as numbers across modules
                codeSplitting: { groups: [{ name: 'crashcat', test: (id) => id !== index }] },
            },
        ],
        plugins: [namespaceModules(), stripDebug(), filesize()],
    },
];
