#!/bin/sh
# Rebuild static/vendor/three/three.js: only the parts of three.js that static/ui uses, in one
# minified file. Run it after importing something new from there. Needs Node.js.
set -eu
out="$(cd "$(dirname "$0")/.." && pwd)/static/vendor/three"
dir="$(mktemp -d)"
trap 'rm -rf "$dir"' EXIT
cd "$dir"
npm init -y > /dev/null
npm install --silent three@0.187.0 esbuild@0.28.2
cat > parts.js <<'PARTS'
export {
  AdditiveBlending, BackSide, BoxGeometry, BufferAttribute, BufferGeometry, CanvasTexture, CapsuleGeometry, CatmullRomCurve3,
  CircleGeometry, Color, CylinderGeometry, DirectionalLight, DoubleSide, ExtrudeGeometry, Group, HemisphereLight, InstancedMesh,
  LatheGeometry, MathUtils, Matrix4, Mesh, MeshBasicMaterial, MeshPhysicalMaterial, MeshStandardMaterial, NeutralToneMapping,
  Object3D, Path, PCFShadowMap, PerspectiveCamera, PlaneGeometry, PMREMGenerator, Points, PointsMaterial, Quaternion, Raycaster,
  RepeatWrapping, Scene, ShaderMaterial, Shape, ShapeGeometry, SphereGeometry, SRGBColorSpace, TextureLoader, TorusGeometry,
  TubeGeometry, Vector2, Vector3, VSMShadowMap, WebGLRenderer,
} from 'three';
export { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
PARTS
npx esbuild parts.js --bundle --format=esm --minify --legal-comments=inline --outfile=three.js
mkdir -p "$out"
cp three.js node_modules/three/LICENSE "$out/"
