"""Estimate visible rectangular top faces in synchronized O3R frames.

All XYZ input is in metres in the configured O3R user frame. Results are
unverified visual proposals: this module never assesses robot safety.
"""
import cv2
import numpy as np


def _normalize_image(amplitude, valid):
    image = np.asarray(amplitude, dtype=np.float64)
    mask = valid & np.isfinite(image)
    if np.count_nonzero(mask) < 10:
        raise ValueError('Too few valid pixels for detection.')
    low, high = np.percentile(image[mask], [2, 98])
    if high <= low:
        raise ValueError('Amplitude image has insufficient contrast.')
    out = np.zeros(image.shape, np.uint8)
    out[mask] = np.clip((image[mask] - low) * 255 / (high-low), 0, 255).astype(np.uint8)
    return out


def analyze(xyz, amplitude, confidence, brick_length_mm=200, brick_width_mm=100):
    """Return numbered 3D rectangle proposals. No identity tracking across frames.

    RGB is not required. The camera's 3D amplitude and confidence images must
    correspond pixel-for-pixel to XYZ. Input may be camera/VPU user frame, and
    the caller must identify that frame in output metadata.
    """
    xyz = np.asarray(xyz, dtype=np.float64)
    amplitude = np.squeeze(np.asarray(amplitude))
    confidence = np.squeeze(np.asarray(confidence))
    if xyz.ndim != 3 or xyz.shape[2] != 3 or amplitude.shape != xyz.shape[:2] or confidence.shape != xyz.shape[:2]:
        raise ValueError('XYZ, amplitude and confidence must have aligned image dimensions.')
    if not 20 <= brick_width_mm <= brick_length_mm <= 1000:
        raise ValueError('Enter plausible brick dimensions in millimetres.')
    if not np.issubdtype(confidence.dtype, np.integer):
        raise ValueError('Confidence image must contain integer flags.')
    h, w = amplitude.shape
    valid = np.isfinite(xyz).all(axis=2) & (np.linalg.norm(xyz, axis=2) > 0)
    valid &= ((confidence.astype(np.uint32) & (1 | 16384)) == 0)
    gray = _normalize_image(amplitude, valid)
    blurred = cv2.GaussianBlur(gray, (3, 3), 0)
    edges = cv2.Canny(blurred, 35, 100)
    edges = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    detected = []
    for contour in contours:
        area = abs(cv2.contourArea(contour))
        if area < 30 or area > w*h*.65:
            continue
        rect = cv2.minAreaRect(contour)
        if min(rect[1]) < 4 or area / max(1.0, rect[1][0]*rect[1][1]) < .65:
            continue
        points = cv2.boxPoints(rect)
        outline = np.rint(points).astype(np.int32)
        if np.any(outline[:,0] < 1) or np.any(outline[:,0] >= w-1) or np.any(outline[:,1] < 1) or np.any(outline[:,1] >= h-1):
            continue
        mask = np.zeros((h, w), dtype=np.uint8)
        cv2.fillConvexPoly(mask, outline, 255)
        mask = cv2.erode(mask, np.ones((3, 3), np.uint8), iterations=1) > 0
        sample = mask & valid
        n, interior = int(sample.sum()), int(mask.sum())
        if n < 12 or n / max(1,interior) < .6:
            continue
        cloud = xyz[sample]
        center = np.median(cloud, axis=0)
        # SVD estimates the visible face plane; the principal direction is the
        # long side only if the measured footprint has a clear long axis.
        _, singular, vectors = np.linalg.svd(cloud-center, full_matrices=False)
        axis, normal = vectors[0], vectors[-1]
        if np.dot(normal, center) > 0: normal = -normal
        minor = np.cross(normal, axis); minor /= np.linalg.norm(minor)
        along = (cloud-center) @ axis; across = (cloud-center) @ minor
        dims = sorted([float(np.ptp(np.percentile(along,[3,97]))*1000),float(np.ptp(np.percentile(across,[3,97]))*1000)],reverse=True)
        # Interior erosion and percentile measurements under-estimate dimensions.
        if not (.55*brick_length_mm <= dims[0] <= 1.35*brick_length_mm and .55*brick_width_mm <= dims[1] <= 1.45*brick_width_mm):
            continue
        rms = float(np.sqrt(np.mean(((cloud-center) @ normal)**2))*1000)
        if not np.isfinite(rms) or rms > 12:
            continue
        warnings = []
        if rms > 5: warnings.append('Top-surface depth fit is noisy.')
        if dims[0] / max(dims[1],1) < 1.3: warnings.append('Long-axis orientation is ambiguous.')
        detected.append({'outline_px': outline.tolist(), 'center_camera_m': center.tolist(),
                         'long_axis_camera': axis.tolist(), 'normal_camera': normal.tolist(),
                         'dimensions_mm': [round(v,1) for v in dims], 'valid_points': n,
                         'valid_fraction': round(n/max(1,interior),3), 'plane_rms_mm': round(rms,2),
                         'warnings': warnings, '_area': area})
    # Nested contours frequently describe the same brick; preserve the larger
    # candidate and reject later candidates with strong overlapping masks.
    detected.sort(key=lambda c: -c['_area'])
    chosen=[]
    for c in detected:
        a=np.zeros((h,w),np.uint8);cv2.fillConvexPoly(a,np.array(c['outline_px'],np.int32),1)
        duplicate=False
        for prev in chosen:
            b=np.zeros((h,w),np.uint8);cv2.fillConvexPoly(b,np.array(prev['outline_px'],np.int32),1)
            if np.count_nonzero(a & b) / max(1,min(np.count_nonzero(a),np.count_nonzero(b))) > .65:
                duplicate=True; break
        if not duplicate: chosen.append(c)
    chosen.sort(key=lambda c:(c['center_camera_m'][1],c['center_camera_m'][0]))
    for i,c in enumerate(chosen,1): c['id']=i; del c['_area']
    return {'candidates':chosen, 'warnings':['Results require visual review; closely touching, hidden or stacked bricks may be missed.'], 'image_width':w,'image_height':h}


def synthetic_frame():
    """Simple two-brick test scene; not a model of real camera noise."""
    h,w=240,320; yy,xx=np.mgrid[0:h,0:w]
    xyz=np.stack(((xx-w/2)*.002,(yy-h/2)*.002,np.full((h,w),1.0)),axis=-1).astype(np.float32)
    amplitude=np.full((h,w),20,dtype=np.float32)
    for x,y in ((35,45),(170,130)):
        amplitude[y:y+50,x:x+100]=210
        xyz[y:y+50,x:x+100,2]=.92
    return {'xyz':xyz,'amplitude':amplitude,'confidence':np.zeros((h,w),np.uint16),'distance':np.linalg.norm(xyz,axis=2)}
