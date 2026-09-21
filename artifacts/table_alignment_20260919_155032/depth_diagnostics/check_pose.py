import sys,json
from pathlib import Path
import cv2
import numpy as np
import torch

root=Path(__file__).resolve().parent
sys.path.insert(0,str(root.parents[2]/'FoundationPose'))
from interactive import load_pose_source_config,prepare_tracker,load_mesh,ScorePredictor,PoseRefinePredictor,dr,check_tracker_depth,draw_trackers
from Utils import nvdiffrast_render

torch.set_num_threads(1)
config=load_pose_source_config(str(root.parent/'capture.yml'))
scorer=ScorePredictor();refiner=PoseRefinePredictor();glctx=dr.RasterizeCudaContext()
report={}
for name in ('primary','table'):
    data=np.load(root/f'{name}_dual_highres.npz')
    spec=config['objects'][0]
    tracker=prepare_tracker(spec,load_mesh(spec.mesh_path),scorer,refiner,glctx,config['validation'])
    frame={'color':data['color'],'depth':data['depth']}
    camera={'cam_K':data['K']}
    pose=tracker['estimator'].register(K=data['K'],rgb=data['color'],depth=data['depth'],ob_mask=data['mask'].astype(np.uint8),iteration=4)
    tracker['pose']=pose;tracker['status']='TRACKING'
    valid,reason=check_tracker_depth(camera,tracker,frame)
    height,width=data['depth'].shape;sw=320;sh=round(height*sw/width);K=data['K'].copy();K[0]*=sw/width;K[1]*=sh/height
    _,rendered,_=nvdiffrast_render(K=K,H=sh,W=sw,ob_in_cams=tracker['estimator'].pose_last.reshape(1,4,4),glctx=glctx,mesh_tensors=tracker['estimator'].mesh_tensors,extra={})
    rendered=rendered[0].detach().cpu().numpy();observed=cv2.resize(data['depth'],(sw,sh),interpolation=cv2.INTER_NEAREST)
    region=rendered>0;measured=region&np.isfinite(observed)&(observed>0)
    report[name]={'valid':bool(valid),'reason':reason,'model_pixels':int(region.sum()),'supported_pixels':int(measured.sum()),'support_fraction':float(measured.sum()/max(1,region.sum())),'pose':pose.tolist()}
    cv2.imwrite(str(root/f'{name}_registered.png'),cv2.cvtColor(draw_trackers(data['color'],data['K'],[tracker]),cv2.COLOR_RGB2BGR))
    print('DIAGNOSTIC',name,report[name],flush=True)
(root/'pose_report.json').write_text(json.dumps(report,indent=2)+'\n')
