"""Marker-identified ring refinement using its 50 cm clear opening."""
import cv2
import numpy as np
from .rings import axes
from .square_pose import center_from_square


def framed_quad(contours, hierarchy, index):
    """Require a closed quadrilateral rim, not merely a hole in a large blob."""
    c=contours[index];parent=int(hierarchy[0,index,3])
    if parent<0:return None
    area=cv2.contourArea(c)
    if area<120:return None
    outer=contours[parent]
    if not 1.08<cv2.contourArea(outer)/area<4.:return None
    quads=[]
    for contour in (c,outer):
        poly=cv2.approxPolyDP(contour,.025*cv2.arcLength(contour,True),True)
        if len(poly)!=4 or not cv2.isContourConvex(poly):return None
        p=poly.reshape(4,2).astype(float)
        p=np.array([p[np.argmin(p.sum(1))],p[np.argmax(p[:,0]-p[:,1])],
                    p[np.argmax(p.sum(1))],p[np.argmin(p[:,0]-p[:,1])]])
        if len(set(map(tuple,p)))!=4:return None
        quads.append(p)
    inner,outer=quads
    if np.any(outer<2) or np.any(outer>157):return None
    a=np.roll(inner,-1,axis=0)-inner;b=np.roll(outer,-1,axis=0)-outer
    # Corresponding inner/outer frame edges must run in the same direction.
    cosine=np.sum(a*b,axis=1)/(np.linalg.norm(a,axis=1)*np.linalg.norm(b,axis=1))
    if np.any(cosine<.94):return None
    return inner


def refine_ring(perception, image, ring, marker_relative, state):
    """Return marker-equivalent position; keep marker estimate if rim is ambiguous.

    The ID and above/below offset always come from the decoded marker. A measured
    inner contour can refine translation, but cannot select another ring by size.
    """
    offset=state.R_arena_body.T@axes(ring)@np.asarray(ring['marker_offset_local'])
    predicted=np.asarray(marker_relative)-offset
    candidates=[]
    masks=[]
    for polarity in (cv2.THRESH_BINARY,cv2.THRESH_BINARY_INV):
        masks.append(cv2.threshold(image,0,255,polarity|cv2.THRESH_OTSU)[1])
        # Local contrast keeps a shaded side of the rim available without changing exposure.
        masks.append(cv2.adaptiveThreshold(image,255,cv2.ADAPTIVE_THRESH_GAUSSIAN_C,polarity,31,5))
    for mask in masks:
        contours,hierarchy=cv2.findContours(mask,cv2.RETR_TREE,cv2.CHAIN_APPROX_SIMPLE)
        if hierarchy is None:continue
        for i,c in enumerate(contours):
            p=framed_quad(contours,hierarchy,i)
            if p is None:continue
            camera_frame=(state.R_arena_body@perception.Rbc).T@axes(ring)
            center=center_from_square({'inner_corners_px':p},camera_frame,ring['width'],ring['height'],perception.K,perception.D)
            if center is None:continue
            # Retain the existing pixel reprojection check and duplicate-rim ranking.
            fitted=perception.solve_known_opening(p,ring,state)
            if fitted is None:continue
            pose=(perception.tbc+perception.Rbc@center,fitted[1],fitted[2])
            distance=np.linalg.norm(pose[0]-predicted)
            if distance>.15:continue
            duplicate=next((j for j,q in enumerate(candidates) if np.max(np.linalg.norm(p-q[2],axis=1))<2.5),None)
            candidate=(distance,pose[0],p,pose[2])
            if duplicate is not None:
                if pose[2]<candidates[duplicate][3]:candidates[duplicate]=candidate
            else:candidates.append(candidate)
    candidates.sort(key=lambda q:q[0])
    if not candidates:return np.asarray(marker_relative),False
    if len(candidates)>1 and candidates[1][0]-candidates[0][0]<.05:return np.asarray(marker_relative),False
    # Both observations contribute: aperture width does not replace marker identity.
    return .5*(predicted+candidates[0][1])+offset,True
