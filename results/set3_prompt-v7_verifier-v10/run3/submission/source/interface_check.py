from cadbase import *


def run():
    design=json.loads((out/'assembly.json').read_text());items={item['id']:item for item in design['instances']};findings={}
    def library_body(ident):
        description=items[ident];path=next(filename for filename in manifest[description['part']]['files'] if filename.endswith('.step'));return Part.read(str(root/'library'/path))
    for actuator,disc in [('carousel_servo','carousel_horn'),('stage_servo','stage_horn'),('feeder_servo','feeder_horn')]:
        motor=library_body(actuator);horn=library_body(disc);relative=np.linalg.inv(items[actuator]['transform'])@np.array(items[disc]['transform']);mounted=transform(horn,relative);common=motor.common(mounted);travel=[]
        for insertion in np.linspace(0,4.5,10):
            partway=transform(mounted,pose(z=4.5-insertion));travel.append([round(insertion,2),round(motor.common(partway).Volume,5)])
        section_radii={}
        for name,shape,height in [('output',motor,44.5),('horn_pilot',horn,1.5)]:
            section=shape.section(Part.makePlane(100,100,V(-50,-50,height)));radii=[]
            for edge in section.Edges:
                curve=edge.Curve
                if hasattr(curve,'Radius'):radii.append(round(curve.Radius,5))
            section_radii[name]=sorted(set(radii))
        findings[actuator]=dict(horn_insertion_depth_vs_overlap_mm3=travel,seated_intersection_mm3=common.Volume,sampled_section_circle_radii_mm=section_radii)
    (out/'evidence/stock_interfaces.json').write_text(json.dumps(findings,indent=2));print(findings)


if __name__=='__main__':run()
