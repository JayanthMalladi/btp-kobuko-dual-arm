"""Write SHARED_FILES.sha256 into every section, after checking each section's copies of the shared
files are identical to the source of truth: reorient-7dof for the all and flip groups, perceive-7dof
for the sense group.

    python3 update_shared_manifest.py                 # every section
    python3 update_shared_manifest.py navigate-7dof   # just one

Edit a shared file in its source, copy it to every section in its group, then run this. It refuses
to write a manifest while any copy differs. See DEVELOPER_GUIDE.md, Part 9.
"""
import hashlib, os, sys
ROOT = os.path.dirname(os.path.abspath(__file__))     # the project folder, wherever it is
SRCS = {'all': os.path.join(ROOT, 'reorient-7dof/src/reorient_behavior/reorient_behavior'),
        'flip': os.path.join(ROOT, 'reorient-7dof/src/reorient_behavior/reorient_behavior'),
        'sense': os.path.join(ROOT, 'perceive-7dof/src/perceive_behavior/perceive_behavior')}
GROUPS = {'all': ['ik.py', 'collision.py', 'arm_commander.py', 'wall_ref.py', 'motion.py', 'node_base.py'],
          'flip': ['choreography.py', 'flip_task.py', 'verify_node.py'],
          'sense': ['vision.py', 'detect.py', 'looking.py', 'perception_node.py', 'sense_task.py']}
SECTIONS = {'reorient-7dof': ('reorient_behavior', ('all', 'flip')),
            'pick-place-7dof': ('pnp_behavior', ('all',)),
            'perceive-7dof': ('perceive_behavior', ('all', 'flip', 'sense')),
            'navigate-7dof': ('navigate_behavior', ('all', 'flip', 'sense'))}
only = sys.argv[1:] or list(SECTIONS)
lines = ['# Files SHARED byte for byte between the sections - one robot, one set of reflexes.',
         '# This manifest is IDENTICAL in every section; each suite fails if its copy of a file in',
         '# a group it belongs to does not match.',
         '#   all   every section: the IK, the planner and world model, the trajectory sender, the',
         '#         wall fit, the parked pose and transits (motion), every task primitive (node_base)',
         '#   flip  the sections that stand objects up - reorient, perceive and navigate: the',
         '#         stand-up choreography, the stand-up cycle (flip_task) and the verification',
         '#   sense the sections that look - perceive and navigate: the camera model and fit',
         '#         (vision), the image pipeline (detect), the look pose, the perception node and',
         '#         the seeing half of the task node (sense_task)',
         '# The source of truth for all and flip is reorient-7dof/src/reorient_behavior/',
         '# reorient_behavior; for sense, perceive-7dof/src/perceive_behavior/perceive_behavior.',
         '# After editing a shared file there, copy it to the sections in its group, regenerate:',
         '#   shasum -a 256 <file>   (sha256sum on Linux) for each, with its group appended.']
for g, files in GROUPS.items():
    for f in files:
        h = hashlib.sha256(open(os.path.join(SRCS[g], f), 'rb').read()).hexdigest()
        lines.append(f'{h}  {f}  {g}')
text = '\n'.join(lines) + '\n'
for sec in only:
    pkg, groups = SECTIONS[sec]
    d = os.path.join(ROOT, sec, 'src', pkg, pkg)
    if not os.path.isdir(d):
        continue
    for g in groups:
        for f in GROUPS[g]:
            a = open(os.path.join(SRCS[g], f), 'rb').read()
            b = open(os.path.join(d, f), 'rb').read() if os.path.exists(os.path.join(d, f)) else None
            assert a == b, f'{sec}/{f} differs from its source - copy it first'
    open(os.path.join(ROOT, sec, 'SHARED_FILES.sha256'), 'w').write(text)
    print('manifest written:', sec)
