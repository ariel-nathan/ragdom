# Third-party notices

The published package bundles the following third-party material. Neither requires anything from you beyond
keeping these notices with the package.

## Jolt Physics, as compiled to WebAssembly by JoltPhysics.js

`dist/` contains the `jolt-physics` 1.1.2 "wasm-compat" build inlined (the WebAssembly binary is embedded as base64 in
the JavaScript), so installing the package does not install `jolt-physics` separately. The TypeScript declarations of
that build are copied to `dist/types/vendor/jolt-physics/`.

- JoltPhysics.js: https://github.com/jrouwe/JoltPhysics.js (MIT)
- Jolt Physics: https://github.com/jrouwe/JoltPhysics (MIT)

```
MIT License

Copyright (c) 2022-2024 Jorrit Rouwe

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## Baked animation clips (Universal Animation Library, Standard tier)

The animated walking and get-up use clips baked from the Universal Animation Library (Standard tier) by Quaternius
(https://quaternius.com), released under CC0 1.0 Universal (public domain dedication,
https://creativecommons.org/publicdomain/zero/1.0/). The baked data is a derivative: retargeted to this package's rig,
resampled and packed. No attribution is required; it is given as provenance.

## Peer dependency, not bundled

`three` (MIT, https://threejs.org) is a peer dependency of the `/three` entry point and is not included.
