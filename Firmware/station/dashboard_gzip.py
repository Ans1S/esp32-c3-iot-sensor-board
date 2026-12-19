"""Generate deterministic flash-resident page representations for the station."""
import gzip
import hashlib
import os
import subprocess
import sys
from pathlib import Path
import re


def page_bytes(source, page):
    # C++ translation normalizes source line endings before parsing raw strings.
    text = source.read_text(encoding="utf-8")
    matches = re.findall(rf'const char k{page}Page\[\].*?R"([A-Z]+)\((.*?)\)\1";', text, re.S)
    if len(matches) != 1:
        raise ValueError(f"Expected exactly one {page} raw string")
    return matches[0][1].encode("utf-8")


def write_changed(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists() or path.read_text(encoding="utf-8") != text:
        path.write_text(text, encoding="utf-8", newline="\n")


def compact_page(plain, tools):
    # The optional tool directory is supplied by the builder, never downloaded here.
    import rcssmin
    import rjsmin

    bundle = tools / "terser.cjs"
    if hashlib.sha256(bundle.read_bytes()).hexdigest() != (
        "9a56763b35425aa5fbb9e66c75960b931089a3380a93507a5c7619ff55703989"
    ):
        raise ValueError("Expected the Terser 5.44.1 browser bundle")
    script = """
        const fs = require('node:fs'), vm = require('node:vm'), context = {};
        vm.runInNewContext(fs.readFileSync(process.argv[1], 'utf8'), context);
        const result = context.Terser.minify_sync(fs.readFileSync(0, 'utf8'),
            {compress: {passes: 2}, mangle: true});
        process.stdout.write(result.code);
    """

    def minify(match):
        code = match[1]
        if len(code) > 2000:
            code = subprocess.check_output(
                ["node", "-e", script, str(bundle)], input=code.encode()
            ).decode()
        else:
            code = rjsmin.jsmin(code)
        return "<script>" + code + "</script>"

    html = re.sub(r"<script>(.*?)</script>", minify, plain.decode(), flags=re.S)
    return re.sub(r"<style>(.*?)</style>",
                  lambda m: "<style>" + rcssmin.cssmin(m[1]) + "</style>",
                  html, flags=re.S).encode()


def generate(source, destination, page="Dashboard", tools=None):
    plain = page_bytes(source, page)
    if tools:
        import zopfli.gzip
        plain = compact_page(plain, tools)
        compressed = zopfli.gzip.compress(plain, numiterations=8)
    else:
        compressed = gzip.compress(plain, compresslevel=9, mtime=0)
    if gzip.decompress(compressed) != plain:
        raise ValueError(f"{page} gzip verification failed")
    # Weak validators can be shared by identity and gzip representations.
    digest = hashlib.sha256(plain).hexdigest()[:24]
    rows = [", ".join(f"0x{b:02x}" for b in compressed[i:i + 16])
            for i in range(0, len(compressed), 16)]
    output = ("#pragma once\n#include <Arduino.h>\n"
              f"static constexpr size_t k{page}PlainSize = {len(plain)};\n"
              f'static constexpr char k{page}Etag[] = "W/\\"{digest}\\"";\n'
              f"static const unsigned char k{page}Gzip[] PROGMEM = {{\n  "
              + ",\n  ".join(rows) + "\n};\n")
    write_changed(destination, output)
    return plain


if "Import" in globals():
    Import("env")  # type: ignore[name-defined]
    project = Path(env.subst("$PROJECT_DIR"))
    build = Path(env.subst("$BUILD_DIR"))
    tools_path = os.environ.get("WCH_WEB_TOOLS")
    tools = Path(tools_path).resolve() if tools_path else None
    if tools:
        sys.path.insert(0, str(tools / "vendor"))
        env.Append(CPPDEFINES=["WCH_COMPACT_WEB"])
    definitions = []
    for page, stem in (("Dashboard", "dashboard"), ("SetupWizard", "setup"),
                       ("Login", "login"), ("Ota", "ota")):
        ota = page == "Ota"
        source = project / ("include/ota_page.h" if ota else "src/web_pages.cpp")
        plain = generate(source, build / f"{stem}_gzip.h", page, tools)
        if tools:
            if b')WCH"' in plain or b"\0" in plain:
                raise ValueError(f"Invalid embedded literal in {page}")
            definition = f'const char k{page}Page[] PROGMEM = R"WCH({plain.decode()})WCH";\n'
            if ota:
                write_changed(build / "ota_page.inc", "static " + definition)
            else:
                definitions.append(definition)
    if tools:
        write_changed(build / "station_pages.inc", "".join(definitions))
        sys.path.pop(0)
    env.Append(CPPPATH=[str(build)])
