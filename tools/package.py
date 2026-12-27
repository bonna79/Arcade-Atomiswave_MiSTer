#!/usr/bin/env python3
"""Build the release zip in MiSTer's SD card structure from the repository (after the owner's tecmosys-mister tool):

  _Arcade/_Atomiswave/_DV1/<title>.mra                   the DV1 / CRT build's MRAs, with _alternatives/ (and _preliminary/, if any)
  _Arcade/cores/AtomiswaveDV1_<YYYYMMDDx>.rbf            its core                       (releases/AtomiswaveDV1_*.rbf, the newest)
  (later _Arcade/_Atomiswave/_HDMI/ and _Arcade/cores/AtomiswaveHDMI_*.rbf the same way, when the HDMI build exists)

  python tools/package.py [YYYYMMDDx]        (default: the newest DV1 RBF in releases/)

Writes dist/Atomiswave_MiSTer_<YYYYMMDDx>.zip, copies the prototype converter tools/aw_rom/awproto.py to dist/awproto.py (it
rebuilds the four unreleased games from their Dreamcast ports and the player's own sets), and prints the SHA-256 of the zip, the
converter and the RBFs for the release notes (dist/RELEASE_NOTES_<YYYYMMDDx>.md, written by hand). dist/ is not in the
repository: attach the zip and awproto.py to the GitHub release. dist/ keeps only the latest release: the zips and notes of
other dates are removed. Unzip the zip over the root of the SD card. No ROMs are in it: the
MAME 0.289 romsets (awbios.zip and the games' zips) go to /media/fat/games/mame/.
"""
import glob
import hashlib
import os
import re
import shutil
import sys
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
DIST = os.path.join(REPO, 'dist')
SETS = {'_DV1': 'AtomiswaveDV1', '_HDMI': 'AtomiswaveHDMI'}      # mra/<set>/ and the core its MRAs ask for
ZIP = 'Atomiswave_MiSTer_%s.zip'


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def newest(core, date=None):
    rbfs = sorted(r for r in glob.glob(os.path.join(REPO, 'releases', core + '_*.rbf'))
                  if re.search(core + r'_\d{8}[a-z]{0,2}\.rbf$', r))
    if date:
        rbfs = [r for r in rbfs if r.endswith('%s_%s.rbf' % (core, date))]
    return rbfs[-1] if rbfs else None


def main(argv):
    dv1 = newest('AtomiswaveDV1', argv[0] if argv else None)
    if not dv1:
        print('no releases/AtomiswaveDV1_YYYYMMDDx.rbf')
        return 1
    date = re.search(r'_(\d{8}[a-z]{0,2})\.rbf$', dv1).group(1)
    os.makedirs(DIST, exist_ok=True)
    out = os.path.join(DIST, ZIP % date)
    rbfs = []
    with zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED) as z:
        for sub, core in SETS.items():
            root = os.path.join(REPO, 'mra', sub)
            rbf = dv1 if core == 'AtomiswaveDV1' else newest(core)
            if not os.path.isdir(root) or not rbf:
                continue
            mras = sorted(glob.glob(os.path.join(root, '**', '*.mra'), recursive=True),
                          key=lambda p: (os.path.dirname(p).lower(), os.path.basename(p).lower()))
            for full in mras:
                z.write(full, '_Arcade/_Atomiswave/%s/%s' % (sub, os.path.relpath(full, root).replace(os.sep, '/')))
            z.write(rbf, '_Arcade/cores/' + os.path.basename(rbf))
            rbfs.append(rbf)
            print('%s: %d MRAs + %s' % (sub, len(mras), os.path.basename(rbf)))
    with zipfile.ZipFile(out) as z:
        for n in z.namelist():
            print('  ' + n)
    for old in glob.glob(os.path.join(DIST, ZIP % '*')) + glob.glob(os.path.join(DIST, 'RELEASE_*_*.md')):
        # only another release's dated files (a draft or other notes stay)
        if re.search(r'_\d{8}[a-z]{0,2}\.(zip|md)$', old) and not re.search(r'_%s\.(zip|md)$' % re.escape(date), old):
            os.remove(old)
            print('removed older %s' % os.path.basename(old))
    proto = os.path.join(DIST, 'awproto.py')
    shutil.copyfile(os.path.join(HERE, 'aw_rom', 'awproto.py'), proto)
    print('  (beside it) awproto.py')
    notes = os.path.join(DIST, 'RELEASE_NOTES_%s.md' % date)
    if not os.path.exists(notes):
        print('(no %s yet: write it)' % os.path.relpath(notes, REPO))
    print('SHA-256:')
    for p in [out, proto] + rbfs:
        print('%s  %s' % (sha256(p), os.path.basename(p)))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
