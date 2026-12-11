"""Author a separate robot-reference layer without modifying the lab baseline.

Standard-library only. NVIDIA asset loading and spawn height require simulator
inspection. The remote asset and its dependencies are not bundled by this layer.
"""
import argparse
from pathlib import Path

ASSET = ('https://omniverse-content-production.s3-us-west-2.amazonaws.com/'
         'Assets/Isaac/6.0/Isaac/Robots/Clearpath/RidgebackFranka/ridgeback_franka.usd')

def build():
    return '''#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
    subLayers = [@chemistry_lab.usda@]
)
over "World"
{
    def Xform "Robot"
    {
        double3 xformOp:translate = (-3.5, -3.2, 0.1)
        float xformOp:rotateZ = -90
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateZ"]
        def Xform "Asset" (
            prepend references = @''' + ASSET + '''@
        )
        {
        }
    }
}
'''

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parents[1]/'scenes/chemistry_lab_robot.usda')
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(build(), encoding='utf-8')
    print(f'Wrote {args.output}; robot motion and spawn pose NOT validated')
