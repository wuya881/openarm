import {defineConfig} from "vite";
export default defineConfig({build:{target:"esnext",minify:false,cssMinify:false},server:{strictPort:true}});
