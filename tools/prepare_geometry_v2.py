"""Build/validate a cost-only archive; all output paths are explicitly supplied."""
import argparse
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from f1tenth_benchmarks.research.overtaking.prepared_geometry_v2 import prepare_geometry, load_prepared_geometry, code_pin


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('build','load'))
    parser.add_argument('--geometry-dir',required=True,type=Path)
    parser.add_argument('--map-yaml',required=True,type=Path)
    parser.add_argument('--archive',required=True,type=Path)
    parser.add_argument('--source-pin',required=True)
    parser.add_argument('--archive-pin')
    parser.add_argument('--geometry-id')
    parser.add_argument('--map-id')
    parser.add_argument('--code-pin',default=None,help='Required independently for load; obtain from reviewed build receipt')
    args=parser.parse_args()
    if args.mode=='build':
        result,_=prepare_geometry(args.geometry_dir,args.map_yaml,args.archive,expected_source_manifest_sha256=args.source_pin)
    else:
        if not all((args.archive_pin,args.geometry_id,args.map_id,args.code_pin)):
            parser.error('load requires --archive-pin --geometry-id --map-id --code-pin')
        _,result=load_prepared_geometry(args.archive,expected_archive_pin=args.archive_pin,
            expected_geometry_id=args.geometry_id,expected_source_pin=args.source_pin,
            expected_map_id=args.map_id,expected_code_pin=args.code_pin,
            source_directory=args.geometry_dir,map_yaml=args.map_yaml)
    print(json.dumps(result,indent=2))


if __name__=='__main__': main()
