from pathlib import Path
HERE = Path(__file__).resolve().parent
D = HERE.parent / 'Data4_12'; OUT = HERE / 'd412'
VIDS = {'t3d6': ('d6t3/d6t3.mp4', 'd6t3/d6t3.xlsx'), 't4d6': ('d6t4/d6t4.mp4', 'd6t4/d6t4.xlsx'),
        't4d6xd': ('d6t4xd/d6t4xd.mp4', 'd6t4xd/d6t4xd.xlsx'), 'd8': ('d8t4/d8t4.mp4', 'd8t4/d8t4.xlsx')}
NAME = {'t3d6': 'D6T3-C', 't4d6': 'D6T4-C', 't4d6xd': 'D6T4-B', 'd8': 'D8T4-C'}
