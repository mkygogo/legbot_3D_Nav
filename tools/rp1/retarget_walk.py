"""Use PartyMimic's existing conversion and R2R tools for a local flat walk."""

import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import numpy as np
import prep_motions
import rp1_data


def main():
    source, output = map(Path, sys.argv[1:])
    # LAFAN1's first straight walk, including the approach to a stop.
    poses = prep_motions.resample(prep_motions.load_lafan_csv(str(source))[:345], 30, 50)
    with TemporaryDirectory(prefix='legbot-rp1-reference-') as directory:
        work = Path(directory)
        motion_dir = work / 'npz'
        motion_dir.mkdir()
        np.savez(motion_dir / 'walk1_subject1.npz', **prep_motions.lean(poses, 50))
        input_csv = work / 'input'
        retargeted = work / 'retargeted'
        rp1_data.g1csv(SimpleNamespace(src=motion_dir, out=input_csv, fps=50, shards=1))
        subprocess.run(['bash', 'tools/data/rp1_retarget.sh', str(input_csv), str(retargeted), '50'],
                       check=True)
        result = retargeted / 'shard_0/walk1_subject1.csv'
        if not result.is_file() or not result.stat().st_size:
            log = result.with_name('log.txt')
            details = '\n'.join(log.read_text(errors='replace').splitlines()[-15:]) if log.is_file() else ''
            raise RuntimeError(f'G1 to RP1 retarget produced no reference\n{details}')
        positions, fps = rp1_data.load_rp1_csv(result, rp1_data.rp1_joints())
        if fps != 50 or len(positions) < 2 or not np.isfinite(positions).all():
            raise ValueError('Retargeted reference must contain finite RP1 poses at 50 Hz')
        output.parent.mkdir(parents=True, exist_ok=True)
        np.savez(output, **prep_motions.lean(positions, fps))
    print(f'Saved {len(positions)} RP1 reference frames to {output}.')


if __name__ == '__main__':
    main()
