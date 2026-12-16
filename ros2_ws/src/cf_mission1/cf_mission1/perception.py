"""Raw Mono8 ArUco and map-associated rectangular gate candidates.

Gate contours are hypotheses, not semantic obstacle-free certificates.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from .geometry import rotation, vec
from .calibration import RawCalibration
from .reference import marker_dimensions


@dataclass
class Observation:
    kind: str
    object_id: str
    frame: int
    stamp: float
    epoch: int
    relative_body: np.ndarray
    normal_body: np.ndarray
    error_px: float


@dataclass
class BearingObservation:
    object_id: str
    frame: int
    stamp: float
    epoch: int
    direction_body: np.ndarray
    min_side_px: float


class Perception:
    def __init__(self, cfg):
        self.cfg = cfg
        panel=cfg.get('gate_perception',{})
        if panel.get('mode','legacy') not in ('legacy','panel_opening'):raise ValueError('unknown gate perception mode')
        for key in ('min_score','ambiguity_score_gap','clahe_clip_limit','tracked_association_m'):
            if key in panel and (type(panel[key]) not in (int,float) or not np.isfinite(panel[key]) or panel[key]<0):raise ValueError('invalid gate perception '+key)
        if 'known_width_pose' in panel and type(panel['known_width_pose']) is not bool:raise ValueError('invalid gate perception known_width_pose')
        board=panel.get('marker_board')
        if board is not None:
            if any(type(board.get(k)) not in (int,float) or not np.isfinite(board[k]) or board[k]<=0 for k in ('code_width_m','code_height_m')):raise ValueError('invalid gate board dimensions')
            entries=board.get('markers',[])
            if len(entries)<2 or len({e['id'] for e in entries})!=len(entries):raise ValueError('gate board needs distinct marker IDs')
            for e in entries:
                if type(e['id']) is not int or not 0<=e['id']<50 or not all(np.isfinite(e[k]) for k in ('right_m','up_m')):raise ValueError('invalid gate board layout')
        self.calibration = RawCalibration(cfg['camera_file'])
        self.K, self.D = self.calibration.K, self.calibration.D
        self.Rbc = rotation(cfg['camera']['R_body_camera'])
        self.tbc = vec(cfg['camera']['t_body_camera'])
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.params = (cv2.aruco.DetectorParameters() if hasattr(cv2.aruco, 'ArucoDetector')
                       else cv2.aruco.DetectorParameters_create())
        self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = (cv2.aruco.ArucoDetector(self.dictionary, self.params)
                         if hasattr(cv2.aruco, 'ArucoDetector') else None)

    def solve(self, points, width, height):
        self.solve_reason='invalid_or_border_corners'
        points = np.asarray(points, np.float64).reshape(4, 2)
        if not np.isfinite(points).all() or np.any(points < 2) or np.any(points > 157):
            return None
        self.solve_reason='marker_too_small'
        if min(np.linalg.norm(points[(i+1)%4]-points[i]) for i in range(4)) < self.cfg['min_marker_side_px']:
            return None
        obj = np.array([[-width/2,height/2,0], [width/2,height/2,0],
                        [width/2,-height/2,0], [-width/2,-height/2,0]], float)
        self.solve_reason='pnp_depth_or_reprojection'
        candidates = []
        for method in (cv2.SOLVEPNP_IPPE, cv2.SOLVEPNP_ITERATIVE):
            try:
                out = cv2.solvePnPGeneric(obj, points, self.K, self.D, flags=method)
                if not out[0]:
                    continue
                for r, t in zip(out[1], out[2]):
                    R, _ = cv2.Rodrigues(r)
                    if not np.isfinite(t).all() or np.any((obj @ R.T + t.reshape(3))[:,2] <= .1):
                        continue
                    projected, _ = cv2.projectPoints(obj, r, t, self.K, self.D)
                    error = float(np.sqrt(np.mean(np.sum((projected.reshape(4,2)-points)**2, axis=1))))
                    if error <= self.cfg['max_reprojection_px']:
                        candidates.append((error, t.reshape(3), R[:,2]))
            except cv2.error:
                continue
        if not candidates:
            return None
        error, t, normal = min(candidates, key=lambda p: p[0])
        if np.dot(normal, t) > 0:  # visible face normal towards camera
            normal = -normal
        self.solve_reason='valid'
        return self.tbc + self.Rbc @ t, self.Rbc @ normal, error

    def solve_known_opening(self, points, target, state):
        """Fit translation from measured corners and known upright map orientation.

        Width is the clear aperture, never the marker code or outside frame width.
        All four measured corners must fit; the prior does not invent missing edges.
        """
        points=np.asarray(points,float).reshape(4,2)
        if not np.isfinite(points).all() or np.any(points<2) or np.any(points>157):return None
        normal=vec(target['normal']);normal=normal/np.linalg.norm(normal)
        side=np.cross([0.,0.,1.],normal);up=np.array([0.,0.,1.])
        w,h=.25,target['height']/2
        offsets=np.array([side*w+up*h,-side*w+up*h,-side*w-up*h,side*w-up*h])
        offsets=(self.Rbc.T@state.R_arena_body.T@offsets.T).T
        rays=cv2.undistortPoints(points.reshape(-1,1,2),self.K,self.D).reshape(-1,2)
        A=[];b=[]
        for (x,y),(ox,oy,oz) in zip(rays,offsets):
            A.extend(([1.,0.,-x],[0.,1.,-y]));b.extend((x*oz-ox,y*oz-oy))
        t=np.linalg.lstsq(A,b,rcond=None)[0];camera=offsets+t
        if np.any(camera[:,2]<=.1):return None
        projected,_=cv2.projectPoints(camera,np.zeros(3),np.zeros(3),self.K,self.D)
        error=float(np.sqrt(np.mean(np.sum((projected.reshape(4,2)-points)**2,axis=1))))
        if error>self.cfg['max_reprojection_px']:return None
        return self.tbc+self.Rbc@t,-state.R_arena_body.T@normal,error

    def detect(self, image, target, frame, stamp, epoch, gate_context=None):
        if image.shape != (160,160) or image.dtype != np.uint8:
            raise ValueError('unmodified raw 160x160 Mono8 required')
        if target['kind']=='gate' and self.cfg.get('gate_perception',{}).get('known_width_pose',False):target=dict(target,width=.5)
        found = []
        self.bearings = []
        self.diagnostics=dict(detected_ids=[],reason='no_marker_detected',pose_rejections=[])
        if target['kind'] == 'marker':
            if self.detector:
                corners, ids, _ = self.detector.detectMarkers(image)
            else:
                corners, ids, _ = cv2.aruco.detectMarkers(image, self.dictionary, parameters=self.params)
            if ids is None:
                return []
            self.diagnostics['detected_ids']=[int(i) for i in ids.ravel()]
            self.diagnostics['reason']='target_id_not_detected'
            for corners_i, marker_id in zip(corners, ids.ravel()):
                if int(marker_id) != target['marker_id']:
                    continue
                # Decoded ID/corners can guide yaw without pretending to know range.
                points=np.asarray(corners_i,float).reshape(4,2)
                side=min(np.linalg.norm(points[(i+1)%4]-points[i]) for i in range(4))
                minimum=self.cfg.get('sequence_guidance',{}).get('bearing_min_side_px',5.)
                if np.isfinite(points).all() and np.all(points>=1) and np.all(points<=158) and side>=minimum:
                    center=cv2.undistortPoints(points.mean(axis=0).reshape(1,1,2),self.K,self.D).reshape(2)
                    ray=self.Rbc@np.array([*center,1.])
                    ray/=np.linalg.norm(ray)
                    if ray[0]>0:
                        self.bearings.append(BearingObservation(target['id'],frame,stamp,epoch,ray,float(side)))
                self.diagnostics['bearing_count']=len(self.bearings)
                self.diagnostics['bearings']=[dict(min_side_px=b.min_side_px,direction_body=b.direction_body.tolist()) for b in self.bearings]
                self.diagnostics['reason']='pose_rejected'
                pose = self.solve(corners_i, *marker_dimensions(target))
                if pose:
                    self.diagnostics['reason']='pose_valid'
                    found.append(Observation('marker', target['id'], frame, stamp, epoch, *pose))
                else:
                    self.diagnostics['pose_rejections'].append(self.solve_reason)
        elif target['kind'] == 'gate':
            if self.cfg.get('gate_perception',{}).get('mode')=='panel_opening':
                if gate_context is None:
                    self.diagnostics['reason']='gate_context_missing';return []
                panel=self.detect_panel(image,target,frame,stamp,epoch,gate_context)
                rules=self.cfg.get('gate_perception',{})
                if not rules.get('marker_board'):return panel
                from .gate_board import detect as detect_board
                pose,report=detect_board(self,image,target,gate_context['state'],gate_context.get('tracked_center_odom'),rules)
                self.diagnostics['marker_board']=report
                if pose is None:return panel
                if panel:
                    # A valid opening takes precedence; board disagreement is diagnostic only.
                    self.diagnostics['board_panel_distance_m']=float(np.linalg.norm(panel[0].relative_body-pose[0]))
                    self.diagnostics['pose_selection']='panel_priority'
                    return panel
                self.diagnostics.update(reason='gate_pose_valid',gate_detector_method='aruco_board',selected_gate_corners=report['corners'],selected_gate_score=0.)
                return [Observation('gate',target['id'],frame,stamp,epoch,*pose)]
            self.diagnostics['reason']='gate_no_rectangle'
            # Use the enclosed opening, not the outer frame's dimensions.
            # Both polarities support dark or light frames without colour assumptions.
            masks=[cv2.threshold(image,0,255,p|cv2.THRESH_OTSU)[1]
                   for p in (cv2.THRESH_BINARY,cv2.THRESH_BINARY_INV)]
            if target.get('opaque_panel'):
                masks.extend(cv2.adaptiveThreshold(image,255,cv2.ADAPTIVE_THRESH_GAUSSIAN_C,p,31,5)
                             for p in (cv2.THRESH_BINARY,cv2.THRESH_BINARY_INV))
                masks.append(cv2.morphologyEx(cv2.Canny(image,40,100),cv2.MORPH_CLOSE,np.ones((3,3),np.uint8)))
            seen=[]
            self.diagnostics['gate_quads']=0
            for method,mask in enumerate(masks):
                if found:break  # fallback, not extra competing poses from threshold halos
                self.diagnostics['gate_detector_method']=method
                contours,hierarchy=cv2.findContours(mask,cv2.RETR_TREE,cv2.CHAIN_APPROX_SIMPLE)
                if hierarchy is None:continue
                for i,c in enumerate(contours):
                    parent=int(hierarchy[0,i,3]);area=cv2.contourArea(c)
                    if parent<0 or area<120:continue
                    outer=contours[parent];outer_area=cv2.contourArea(outer)
                    if outer_area/area<=1.08:continue
                    if not target.get('opaque_panel') and outer_area/area>=4.:continue
                    poly=cv2.approxPolyDP(c,.025*cv2.arcLength(c,True),True)
                    frame_poly=cv2.approxPolyDP(outer,.025*cv2.arcLength(outer,True),True)
                    if len(poly)!=4 or not cv2.isContourConvex(poly):continue
                    if not target.get('opaque_panel') and len(frame_poly)!=4:continue
                    if not target.get('opaque_panel') and (np.any(frame_poly<=1) or np.any(frame_poly>=158)):continue
                    p=poly.reshape(4,2).astype(float)
                    p=np.array([p[np.argmin(p.sum(1))],p[np.argmax(p[:,0]-p[:,1])],
                                p[np.argmax(p.sum(1))],p[np.argmin(p[:,0]-p[:,1])]])
                    if len(set(map(tuple,p)))!=4:continue
                    if any(np.max(np.linalg.norm(p-q,axis=1))<2. for q in seen):continue
                    seen.append(p.copy());self.diagnostics['gate_quads']+=1
                    pose=self.solve(p,target['width'],target['height'])
                    if pose:
                        found.append(Observation('gate',target['id'],frame,stamp,epoch,*pose))
                    else:self.diagnostics['pose_rejections'].append(self.solve_reason)
            self.diagnostics.update(reason='gate_pose_valid' if found else 'gate_no_valid_opening',
                                    gate_candidates=len(found))
        return found

    def detect_panel(self,image,target,frame,stamp,epoch,context):
        """Four-edge panel opening detection, with the same map/normal association as guidance."""
        from .gate_lines import opening_quads
        state=context['state'];rules=self.cfg.get('gate_perception',{})
        normal=np.asarray(target['normal'],float);normal/=np.linalg.norm(normal)
        nominal_center=np.asarray(target['position'],float)
        prior=context.get('tracked_center_odom')
        center=nominal_center if prior is None else np.asarray(prior)+state.position-state.odom
        side=np.cross([0.,0.,1.],normal);up=np.array([0.,0.,1.])
        w,h=target['width']/2,target['height']/2
        corners=center+np.array([-side*w+up*h,side*w+up*h,side*w-up*h,-side*w-up*h])
        camera=(self.Rbc.T@(state.R_arena_body.T@(corners-state.position).T-self.tbc[:,None])).T
        self.diagnostics.update(reason='gate_no_supported_panel',gate_detector_method='panel_lines',aperture_width_m=.5,aperture_height_m=target['height'],gate_quads=0,gate_candidates=0,gate_hypotheses=[],gate_prior='map' if prior is None else 'confirmed_visual_odometry')
        if np.any(camera[:,2]<=.1):return []
        projected,_=cv2.projectPoints(camera,np.zeros(3),np.zeros(3),self.K,self.D)
        expected=projected.reshape(4,2)
        enhanced=None
        if rules.get('clahe_clip_limit',0)>0:
            enhanced=cv2.createCLAHE(clipLimit=float(rules['clahe_clip_limit']),tileGridSize=(8,8)).apply(image)
        proposals=opening_quads(image,expected,min_score=rules.get('min_score',36.),edge_image=enhanced,aspect_ratio=target['width']/target['height'],known_geometry=rules.get('known_width_pose',False))
        self.diagnostics['gate_quads']=len(proposals)
        guidance=self.cfg.get('gate_guidance',{})
        accepted=[]
        for proposal in proposals:
            strong=proposal['original_score']>=rules.get('min_score',36.)
            pose=(self.solve_known_opening(proposal['corners'],target,state) if rules.get('known_width_pose',False) and not strong
                  else self.solve(proposal['corners'],target['width'],target['height']))
            reason='known_geometry_reprojection' if rules.get('known_width_pose',False) else self.solve_reason
            if pose:
                relative,face,error=pose;observed_normal=-state.R_arena_body@face
                innovation=float(np.linalg.norm(state.position+state.R_arena_body@relative-nominal_center))
                if abs(observed_normal[2])>.15 or observed_normal@normal<np.cos(guidance.get('normal_tolerance_rad',.35)):reason='gate_normal_mismatch'
                elif innovation>guidance.get('map_association_m',1.5):reason='gate_map_association'
                elif prior is not None and np.linalg.norm(state.odom+state.R_arena_body@relative-prior)>rules.get('tracked_association_m',.3):reason='gate_confirmed_plane_mismatch'
                else:
                    obs=Observation('gate',target['id'],frame,stamp,epoch,*pose)
                    if rules.get('known_width_pose',False):proposal=dict(proposal,strong=strong,score=(proposal['original_score'] if strong else proposal['score']-20*error))
                    accepted.append((proposal,obs));reason='associated'
            self.diagnostics['gate_hypotheses'].append(dict(corners=proposal['corners'].tolist(),score=proposal['score'],reason=reason))
        self.diagnostics['gate_candidates']=len(accepted)
        if not accepted:return []
        # Distinct similarly supported apertures remain ambiguous; no arbitrary first contour.
        if any(p.get('strong',False) for p,o in accepted):
            accepted=[(p,o) for p,o in accepted if p.get('strong',False)]
        accepted.sort(key=lambda pair:-pair[0]['score'])
        best,obs=accepted[0]
        for other,candidate in accepted[1:]:
            if best['score']-other['score']<rules.get('ambiguity_score_gap',6.) and np.linalg.norm(candidate.relative_body-obs.relative_body)>.2:
                self.diagnostics['reason']='ambiguous_panel_opening';return []
        self.diagnostics.update(reason='gate_pose_valid',selected_gate_corners=best['corners'].tolist(),selected_gate_score=best['score'])
        return [obs]
