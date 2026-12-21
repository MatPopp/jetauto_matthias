// Builds one file with everything in it (three.js, too), so that the page needs no internet:
//   npm ci && npm run build
import { defineConfig } from "vite"

export default defineConfig({
  build: {
    outDir: "dist",
    lib: { entry: "src/world_view.js", formats: ["es"], fileName: () => "world_view.mjs" },
  },
})
