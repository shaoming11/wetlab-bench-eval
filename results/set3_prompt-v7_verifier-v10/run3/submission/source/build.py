from feeder import auger_drive
from robot_parts import *


def build():
    frame();arm_plates();jaws();scale_mount();rack_and_box()
    turn_drive('carousel',carousel,9.3,[(-180,-7),(-180,91)],-180)
    turn_drive('stage',stage,7.3,[(0,-12),(0,12)],0);auger_drive();labware()
    nuts=[item for item in instances.values() if 'T-nut_' in item['part']]
    for entry in steps:
        entry['add']=[ident for ident in entry['add'] if ident not in {item['id'] for item in nuts}]
        entry['insert_dir']={ident:vec for ident,vec in entry['insert_dir'].items() if ident in entry['add'] or ident==entry.get('mount')}
    steps[:]=[entry for entry in steps if entry['add'] or entry.get('mount')]
    cradle_step=next(entry for entry in steps if 'box_cradle' in entry['add']);steps.remove(cradle_step);last_clamp=max(index for index,entry in enumerate(steps) if any(ident.endswith('_clamp') for ident in entry['add']));steps.insert(last_clamp+1,cradle_step)
    for rail in ['left_rail','spine_rail','right_rail']:
        lateral=instances[rail]['transform'][0][3];items=[item for item in nuts if abs(item['transform'][0][3]-lateral)<.001];items.sort(key=lambda item:item['transform'][1][3]); ids=[item['id'] for item in items]; position=next(ii for ii,entry in enumerate(steps) if rail in entry['add']);steps.insert(position+1,dict(name='Feed indexed nuts from rear end of '+rail,scope='bench',add=ids,insert_dir={ident:[0,-1,0] for ident in ids}))
    save()


if __name__=='__main__':build()
