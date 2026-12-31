#!/usr/bin/env python3
"""Build the Agro Field v1 USDA layer for the GA container using local plant assets."""
import argparse
import json
import random
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src"))
from ugv_route_planning.filesystem import sha256
from ugv_route_planning.planning.scenario import Scenario

MAP = ROOT/"assets/agro-field-v1/scenario.json"
ASSETS = Path.home()/"robotics/research-data/assets"
MOUNT = "/workspace/research-data/assets"
CROPS = "fieldforge-ab0784c"
MATERIALS = "polyhaven-agro-v1"
SEED = 42


def material(name, texture):
    path = "/AgroField/" + name
    return f'''def Material "{name}" {{
    token outputs:surface.connect = <{path}/Surface.outputs:surface>
    def Shader "Surface" {{
        uniform token info:id = "UsdPreviewSurface"
        color3f inputs:diffuseColor.connect = <{path}/Texture.outputs:rgb>
        float inputs:roughness = 0.9
        token outputs:surface
    }}
    def Shader "Texture" {{
        uniform token info:id = "UsdUVTexture"
        asset inputs:file = @{MOUNT}/{MATERIALS}/{texture}_diff_2k.jpg@
        token inputs:sourceColorSpace = "sRGB"
        token inputs:wrapS = "repeat"
        token inputs:wrapT = "repeat"
        float2 inputs:st.connect = <{path}/UV.outputs:result>
        float3 outputs:rgb
    }}
    def Shader "UV" {{
        uniform token info:id = "UsdPrimvarReader_float2"
        string inputs:varname = "st"
        float2 outputs:result
    }}
}}'''


def surface(name, look, points, cols, tile):
    indices = []
    for i in range(len(points)-cols):
        if (i+1) % cols:
            indices.extend((i, i+cols, i+cols+1, i+1))
    uv = [(round(x/tile, 4), round(y/tile, 4)) for x,y,z in points]
    return f'''def Mesh "{name}" (prepend apiSchemas = ["MaterialBindingAPI"]) {{
    uniform token subdivisionScheme = "none"
    point3f[] points = {points}
    int[] faceVertexCounts = {[4]*(len(indices)//4)}
    int[] faceVertexIndices = {indices}
    texCoord2f[] primvars:st = {uv} (interpolation = "vertex")
    rel material:binding = </AgroField/{look}>
}}'''


def collider(name, x, y, height, size=None, radius=None):
    if size:
        shape = "Cube"
        dims = f"double size = 1\n    float3 xformOp:scale = ({size[0]}, {size[1]}, {height})"
        order = '["xformOp:translate", "xformOp:scale"]'
    else:
        shape = "Cylinder"
        dims = f'uniform token axis = "Z"\n    double radius = {radius}\n    double height = {height}'
        order = '["xformOp:translate"]'
    z = -height/2 if name == "Ground" else height/2
    return f'''def {shape} "{name}" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {{
    token visibility = "invisible"
    {dims}
    double3 xformOp:translate = ({x}, {y}, {z})
    uniform token[] xformOpOrder = {order}
}}'''


def plant(name, path, xyz, angle, scale, tilt=0):
    # Transform the parent, preserving authoring transforms on the referenced root.
    return f'''def Xform "{name}" {{
    double3 xformOp:translate = {xyz}
    float xformOp:rotateZ = {angle:.2f}
    float xformOp:rotateX = {tilt}
    float3 xformOp:scale = ({scale:.4f}, {scale:.4f}, {scale:.4f})
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateZ", "xformOp:rotateX", "xformOp:scale"]
    def Xform "Model" (
        instanceable = true
        prepend references = @{MOUNT}/{path}@
    ) {{}}
}}'''


def field(scene):
    rng = random.Random(SEED)
    yield '''#usda 1.0
(
    defaultPrim = "AgroField"
    metersPerUnit = 1
    upAxis = "Z"
    doc = "Corn models by Łukasiewicz – PIT, CC BY-NC-SA 4.0. Tree and soil by Poly Haven, CC0."
)
def Xform "AgroField" {'''
    yield material("PathSoil", "brown_mud_dry")
    yield material("RaisedSoil", "farm_soil")
    size = tuple(b-a for a,b in zip(scene.low, scene.high))
    yield collider("Ground", 0, 0, 0.2, size=size)
    # Decorative soil stays below the navigation overlay. The robot uses the original plane.
    yield surface("Soil", "PathSoil", [(x,y,0.003) for x in (-12,12) for y in (-10,10)], 2, 3.2)
    for o in scene.obstacles:
        x,y = o.center
        if o.kind == "circle":
            yield collider(o.prim, x, y, 2.5, radius=o.radius)
            yield plant(o.prim+"_Tree", MATERIALS+"/jacaranda_tree_1k.usdc",
                        (x,y,0), rng.uniform(0,360), rng.uniform(0.137,0.158))
            continue
        length,width = o.size
        yield collider(o.prim, x, y, 0.30, size=o.size)
        points = []
        profile = (0, 0.16, 0.25, 0.28, 0.29, 0.27, 0.26, 0.27, 0.29, 0.28, 0.25, 0.16, 0)
        for i in range(91):
            for j,h in enumerate(profile):
                z = min(1,i/2,(90-i)/2) * h * rng.uniform(.97,1.03)
                points.append((round(x + (i/90-.5)*length,4),
                               round(y + (j/12-.5)*width,4), round(z,4)))
        yield surface(o.prim+"_Soil", "RaisedSoil", points, len(profile), 1.65)
        for row,offset in enumerate((-0.2,0.2)):
            for i in range(24):
                stem = f"corn_v3_{rng.randint(1,10):02d}"
                loc = (round(x+(i-11.5)*.37+rng.uniform(-.03,.03),4),
                       round(y+offset+rng.uniform(-.018,.018),4), .255)
                yield plant(f"{o.prim}_Plant_{row}_{i}", f"{CROPS}/Corn/V3/{stem}/{stem}.usd",
                            loc, rng.uniform(0,360), rng.uniform(2.0,2.7), 90)
    yield '}'


def build(output):
    sources = {}
    for folder in (CROPS, MATERIALS):
        manifest = MAP.parent/f"{folder}.json"
        for name, digest in json.loads(manifest.read_text(encoding="utf-8"))["sha256"].items():
            if sha256(ASSETS/folder/name) != digest:
                raise ValueError(f"Asset checksum mismatch: {name}")
        sources[folder] = sha256(manifest)
    layer = "\n".join(field(Scenario.load(MAP)))+"\n"
    output.mkdir(exist_ok=False)
    (output/"field.usda").write_text(layer, encoding="utf-8")
    shutil.copyfile(MAP, output/"scenario.json")
    shutil.copyfile(__file__, output/Path(__file__).name)
    shutil.copyfile(ASSETS/CROPS/"LICENSE", output/"LICENSE-corn")
    (output/"sources.json").write_text(json.dumps(dict(seed=SEED, manifests=sources,
        field_sha256=sha256(output/"field.usda")), indent=2)+"\n")
    print(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    build(parser.parse_args().output_dir)
