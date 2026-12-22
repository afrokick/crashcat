export default {
    input: './flags.js',
    external: [],
    transform: {
        define: { __CRASHCAT_SHAPE_CASTS__: 'false', __CRASHCAT_SPHERE_HANDLERS__: 'false' },
    },
    output: {
        file: 'dist/flags.js',
        format: 'es',
        // names stay, so that the check can look for them
        minify: { compress: true, mangle: false, codegen: false },
    },
};
