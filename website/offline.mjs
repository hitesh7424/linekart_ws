// Bundle a portable copy for laptops without a running development server.
import { build } from 'vite'
import { readFile, writeFile } from 'node:fs/promises'

const { output } = await build({
  build: {
    write: false,
    assetsInlineLimit: Infinity,
    cssCodeSplit: false,
    rolldownOptions: { output: { codeSplitting: false } },
    chunkSizeWarningLimit: 10000,
  },
})
const script = output.find((file) => file.type === 'chunk' && file.isEntry)
const css = output.find((file) => file.fileName.endsWith('.css'))
const html = (await readFile('index.html', 'utf8'))
  .replace(/<script id="local-file">[^]*?<\/script>/, '')
  .replaceAll(
    './mark.svg',
    'data:image/svg+xml;base64,' + (await readFile('mark.svg')).toString('base64'),
  )
  .replace('<link rel="stylesheet" href="./style.css" />', () => '<style>' + css.source + '</style>')
  .replace(
    /<script type="module">[^]*?<\/script>/,
    () => '<script type="module">' + script.code.replaceAll('</script', '<\\/script') + '</script>',
  )
await writeFile('dist/LineCart.html', html)
