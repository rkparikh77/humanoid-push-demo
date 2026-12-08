# Third-party files in this repository

Everything under `assets/` and `vendor/` is redistributed unmodified, byte for byte, under the licence of the
project that made it. None of these projects publishes a NOTICE file at the version used.

| Files | From | Version | Licence | Copyright |
|---|---|---|---|---|
| `assets/t1/t1_policy.onnx`, `assets/t1/_src/locomotion/t1/xmls/*.xml` | https://github.com/google-deepmind/mujoco_playground (`rss2025/mujoco_playground/experimental/sim2sim/onnx/` and `_src/locomotion/t1/xmls/`) | commit `380e5bdc05fd9b5cbb8df3067e888b00f0f79c02` | Apache-2.0, `LICENSE-mujoco_playground-Apache-2.0.txt` | Google LLC (file headers) |
| `assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/*.stl` | https://github.com/google-deepmind/mujoco_menagerie (`booster_t1/assets/`) | commit `1b86ece576591213e2b666ebf59508454200ca97` | Apache-2.0, `LICENSE-booster_t1-model-Apache-2.0.txt` | the licence file names no holder; the model's README credits Booster Robotics, whose URDF it derives from |
| `vendor/mujoco/mujoco.js`, `mujoco.wasm` | npm `@mujoco/mujoco` (https://github.com/google-deepmind/mujoco, `wasm/`) | 4.1.0 | Apache-2.0, `LICENSE-mujoco-Apache-2.0.txt` | Google DeepMind |
| `vendor/ort/*` | npm `onnxruntime-web` (https://github.com/microsoft/onnxruntime) | 1.31.1 | MIT, `LICENSE-onnxruntime-MIT.txt` | Microsoft Corporation |
| `vendor/three/*` | npm `three` (https://github.com/mrdoob/three.js) | 0.187.0 | MIT, `LICENSE-three.js-MIT.txt` | three.js authors |

The folder layout under `assets/t1/` copies the upstream one so that the scene file's relative mesh paths
resolve without editing it. `assets/t1/measured.json` is this project's own data (MIT).

Git blob hashes (`git hash-object <file>`), which can be compared with the upstream trees at the versions above
for the two asset repositories, and SHA-256 for the npm files:

```
6950c6081fe061306cf1dd97d52476072bdd18e6  assets/t1/_src/locomotion/t1/xmls/scene_mjx_feetonly_flat_terrain.xml
7622fe18efc2168952d0fdbd4bfdbae69cf6197f  assets/t1/_src/locomotion/t1/xmls/sensor.xml
3d155a617a78f8480eaa010f973ed51676a7b90b  assets/t1/_src/locomotion/t1/xmls/t1_mjx_feetonly.xml
0693be32f9c4e56a2eae76532a2e8b8aa6036055  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/AL1.stl
3be09bac136911a40de8d6c7b31a093530b4827d  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/AL2.stl
b605c8982db18b6a393824261ad339f8e9b7f4e1  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/AL3.stl
2be2cec6e810179c185fee2cf389297f7ea42e2f  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/AR1.stl
1994df8712703b920a64dc52ddcbfb30a317cca3  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/AR2.stl
e2e4f9fc2bc558977b1fc2dd26efa3e21c683289  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/AR3.stl
1be45499253afab9e6406818937b6c76f8a54c7c  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/Ankle_Cross_Left.stl
6846acc024099209f692f76fce7d85cb4643e92a  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/Ankle_Cross_Right.stl
24fd45dd205d7250aacaaa2632bea22babd0d682  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/H1.stl
b14dfb1f641f3931708eb608e6d6ad26c0d437d7  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/H2.stl
575936e1ff61e3ce084d5723e00d48fed5d0d69b  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/Hip_Pitch_Left.stl
6a2403902128538b79b23f43a6b04566225c0591  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/Hip_Pitch_Right.stl
e335084b1b1f4361e6108b4bd0bba7c2f3f458a7  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/Hip_Roll_Left.stl
dbb7e59d2bde778e31b96b10cb606eda912e6dd7  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/Hip_Roll_Right.stl
cf9eb06a400439aa2163c93b98ea2ecede500fcb  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/Hip_Yaw_Left.stl
7fc809ef32a6aa1d818b829f3ae7ebdc7d0af701  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/Hip_Yaw_Right.stl
61dec2964484987d08dd5d33d7932adbba047329  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/Shank_Left.stl
69d3d6b6b1f3d2ed5303a00907e748121a1ecaea  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/Shank_Right.stl
d27dfe2cf0d6a2cc7d030aba882c459f43531905  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/Trunk.stl
ceb119800a19f675cdac870571377813350489d7  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/Waist.stl
437364788939dae9fdca70ebae1a2a11be64076e  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/left_foot_link.stl
d6fe8a048898e3c9fc821037e83c296b7bea75a5  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/left_hand_link.stl
207ee115529e0599344fa6fb80b98fb44a724afb  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/right_foot_link.stl
850c11023499f8bc57307e6325814ef10324fd51  assets/t1/external_deps/mujoco_menagerie/booster_t1/assets/right_hand_link.stl
3b1db466bb2dbec4eb786d0a76f7ca64bf1939da  assets/t1/t1_policy.onnx
34ac064deba9c3444404fe1d0515c5b03666a3465160faf4fe2169eb3caed4ce  vendor/mujoco/mujoco.js
b4b59d8129e7435b1f756cbdd58b8b20bb52f79026efbb84866a18dc6483d42b  vendor/mujoco/mujoco.wasm
30ed0b5cd1182ede931fea448afb567d4dc705ec957af09f108a2be5f770dac3  vendor/ort/ort-wasm-simd-threaded.mjs
4b884c203b0fa48d057be3332c65513ff85aa3c5bddd6946acc0fab7ecda001d  vendor/ort/ort-wasm-simd-threaded.wasm
c21d9c326d453a4a61398270c804d5979e118540597cb0c07f7b3d64e6098234  vendor/ort/ort.wasm.min.mjs
613e370f76638fdef83926642bf256dc9615684922de1ce1f63a8583e5d78578  vendor/three/three.core.js
104f56145899722094556490d787aae0617cc2fc3382f31df02d724ea1aee341  vendor/three/three.module.js
```
