import { spawn } from "node:child_process";
import { existsSync, mkdirSync, mkdtempSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { createServer } from "vite";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const OUT_DIR = path.join(ROOT, "public", "thumbnails");

function findBrowserExecutable() {
  const candidates = [
    process.env.CHROME_PATH,
    "C:\\Program Files\\Google\\Chrome\\Application\\chrome.exe",
    "C:\\Program Files (x86)\\Google\\Chrome\\Application\\chrome.exe",
    "C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe",
    "/usr/bin/chromium",
    "/usr/bin/google-chrome",
  ];
  for (const item of candidates) {
    if (item && existsSync(item)) {
      return item;
    }
  }
  throw new Error("No se encontró Chrome/Edge para renderizar las miniaturas WebP.");
}

function readBody(req) {
  return new Promise((resolve, reject) => {
    const chunks = [];
    req.on("data", (c) => chunks.push(c));
    req.on("end", () => resolve(Buffer.concat(chunks).toString("utf8")));
    req.on("error", reject);
  });
}

async function run() {
  mkdirSync(OUT_DIR, { recursive: true });
  const browserExe = findBrowserExecutable();
  const profileDir = mkdtempSync(path.join(tmpdir(), "landingsim-thumbs-"));

  let browser = null;
  let server = null;
  let finished = false;
  let exitCode = 0;

  let resolveDone;
  const donePromise = new Promise((resolve) => {
    resolveDone = resolve;
  });

  const thumbPlugin = {
    name: "thumb-capture-server",
    configureServer(srv) {
      srv.middlewares.use(async (req, res, next) => {
        const rawUrl = req.url ?? "";
        if (rawUrl.startsWith("/__save-thumb") && req.method === "POST") {
          const url = new URL(rawUrl, "http://127.0.0.1");
          const fileName = path.basename(url.searchParams.get("name") ?? "");
          if (!fileName.endsWith(".webp")) {
            res.statusCode = 400;
            res.end("Nombre inválido");
            return;
          }
          const base64 = await readBody(req);
          const buf = Buffer.from(base64, "base64");
          const outPath = path.join(OUT_DIR, fileName);
          writeFileSync(outPath, buf);
          console.log(`Generada: public/thumbnails/${fileName} (${buf.byteLength} bytes)`);
          res.statusCode = 200;
          res.end("ok");
          return;
        }
        if (rawUrl === "/__done" && req.method === "POST") {
          res.statusCode = 200;
          res.end("ok");
          if (!finished) {
            finished = true;
            resolveDone();
          }
          return;
        }
        if (rawUrl === "/__error" && req.method === "POST") {
          const msg = await readBody(req);
          console.error(`Error en captura de miniatura:\n${msg}`);
          res.statusCode = 200;
          res.end("ok");
          if (!finished) {
            finished = true;
            exitCode = 1;
            resolveDone();
          }
          return;
        }
        next();
      });
    },
  };

  try {
    server = await createServer({
      root: ROOT,
      logLevel: "error",
      plugins: [thumbPlugin],
      server: {
        host: "127.0.0.1",
        port: 0,
        strictPort: false,
      },
    });
    await server.listen();
    const addr = server.httpServer?.address();
    if (!addr || typeof addr === "string") {
      throw new Error("No se pudo obtener el puerto del servidor Vite.");
    }
    const targetUrl = `http://127.0.0.1:${addr.port}/scripts/thumbs/index.html`;

    const stderrChunks = [];
    browser = spawn(
      browserExe,
      [
        "--headless=new",
        "--disable-gpu-sandbox",
        "--ignore-gpu-blocklist",
        "--use-gl=angle",
        "--use-angle=swiftshader",
        "--enable-unsafe-swiftshader",
        "--no-sandbox",
        "--no-first-run",
        "--no-default-browser-check",
        "--disable-extensions",
        "--disable-background-networking",
        `--user-data-dir=${profileDir}`,
        targetUrl,
      ],
      { stdio: ["ignore", "ignore", "pipe"] },
    );
    browser.stderr?.on("data", (chunk) => stderrChunks.push(chunk));
    browser.on("exit", (code) => {
      if (!finished && code !== null && code !== 0) {
        finished = true;
        exitCode = 1;
        console.error(`El navegador cerró con código ${code}.\n${Buffer.concat(stderrChunks).toString("utf8")}`);
        resolveDone();
      }
    });

    const timeout = setTimeout(() => {
      if (!finished) {
        finished = true;
        exitCode = 1;
        const stderrText = Buffer.concat(stderrChunks).toString("utf8").trim();
        console.error(`Tiempo de espera agotado generando miniaturas WebP.${stderrText ? `\n${stderrText}` : ""}`);
        resolveDone();
      }
    }, 45000);

    await donePromise;
    clearTimeout(timeout);
  } finally {
    if (browser !== null && !browser.killed) {
      browser.kill();
    }
    if (server !== null) {
      await server.close();
    }
    try {
      rmSync(profileDir, { recursive: true, force: true });
    } catch {
      //Windows puede retener archivos temporales del navegador unos milisegundos tras kill()
    }
  }

  process.exit(exitCode);
}

run().catch((err) => {
  console.error(err);
  process.exit(1);
});
