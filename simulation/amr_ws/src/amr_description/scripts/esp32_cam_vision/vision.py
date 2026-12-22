"""Calibrated black-tape lane perception. X is right, Y is forward (metres)."""
from dataclasses import dataclass, asdict
import itertools, json, math
import numpy as np
from scipy import ndimage as ndi
from PIL import Image, ImageDraw

@dataclass
class Config:
    # Four image points: far-left, far-right, near-right, near-left.
    points: list
    rectangle_width_m: float = .4
    near_m: float = .15
    far_m: float = .85
    half_width_m: float = .65
    ppm: int = 400
    tape_threshold: int = 80
    lane_width_m: float = .40
    lookahead_m: float = .45
    calibration_size: list | None = None

    @classmethod
    def load(cls, path):
        with open(path) as f:
            return cls(**json.load(f))

    def save(self, path):
        with open(path, 'w') as f:
            json.dump(asdict(self), f, indent=2)

    @property
    def shape(self):
        return (round((self.far_m-self.near_m)*self.ppm)+1,
                round(2*self.half_width_m*self.ppm)+1)

def warp_coefficients(c):
    """Pillow requires inverse perspective mapping: ground-grid pixel -> camera pixel."""
    if not (0 < c.near_m < c.lookahead_m < c.far_m and c.rectangle_width_m > 0
            and c.half_width_m > c.rectangle_width_m/2 and c.ppm > 0):
        raise ValueError("Invalid calibration dimensions")
    h,w = c.shape
    a = (c.half_width_m-c.rectangle_width_m/2)*c.ppm
    b = (c.half_width_m+c.rectangle_width_m/2)*c.ppm
    target = [(a,0),(b,0),(b,h-1),(a,h-1)]
    if len(c.points) != 4:
        raise ValueError("Exactly four calibration points required")
    M=[]; rhs=[]
    for (x,y),(u,v) in zip(target,c.points):
        M.extend([[x,y,1,0,0,0,-u*x,-u*y],[0,0,0,x,y,1,-v*x,-v*y]])
        rhs.extend([u,v])
    return np.linalg.solve(np.array(M),np.array(rhs))

class Detector:
    def __init__(self,c):
        self.c=c
        self.coeffs=warp_coefficients(c)

    def process(self, image, lane="single"):
        if self.c.calibration_size and list(image.size)!=self.c.calibration_size:
            raise ValueError("Camera resolution changed; recalibrate")
        h,w=self.c.shape
        grid=image.convert("L").transform((w,h),Image.Transform.PERSPECTIVE,
            self.coeffs,Image.Resampling.BILINEAR,fillcolor=255)
        valid=Image.new("L",image.size,255).transform((w,h),Image.Transform.PERSPECTIVE,
            self.coeffs,Image.Resampling.NEAREST,fillcolor=0)
        mask=(np.asarray(grid)<self.c.tape_threshold)&(np.asarray(valid)>0)
        return self.detect_grid(mask,lane)

    def detect_grid(self,mask,lane="single"):
        c=self.c
        if lane not in ("single","left","right"):
            raise ValueError("lane must be single, left or right")
        if mask.shape!=c.shape:
            raise ValueError("Invalid grid shape")
        # Close tiny gaps and remove small isolated blobs.
        cleaned=ndi.binary_closing(mask,structure=np.ones((5,3)))
        labels,n=ndi.label(cleaned,structure=np.ones((3,3)))
        h,w=mask.shape
        lines=[]
        for i,sl in enumerate(ndi.find_objects(labels),1):
            if sl is None: continue
            yy,xx=np.where(labels[sl]==i)
            yy+=sl[0].start; xx+=sl[1].start
            if len(yy)<25 or np.ptp(yy)<.22*c.ppm: continue
            # Fit one centre per image row, so thick tape does not bias the fit.
            rows=np.unique(yy)
            cols=np.bincount(yy,weights=xx)[rows]/np.bincount(yy)[rows]
            ys=c.far_m-rows/c.ppm
            xs=cols/c.ppm-c.half_width_m
            slope,b=np.polyfit(ys,xs,1)
            res=np.abs(xs-(slope*ys+b))
            inliers=res<.025
            if inliers.sum()<.20*c.ppm: continue
            slope,b=np.polyfit(ys[inliers],xs[inliers],1)
            rms=float(np.sqrt(np.mean((xs[inliers]-(slope*ys[inliers]+b))**2)))
            lo=float(ys[inliers].min()); hi=float(ys[inliers].max())
            if abs(slope)>1.3 or rms>.023 or not lo-.045<=c.lookahead_m<=hi+.045:
                continue
            # Reject wide dark blobs at a representative row.
            widths=np.bincount(yy)[rows]/c.ppm
            if not .005<=float(np.median(widths))<=.065: continue
            quality=float(np.clip((hi-lo)/(c.far_m-c.near_m),0,1)*(1-rms/.035))
            lines.append((float(slope),float(b),quality))
        lines.sort(key=lambda l:l[0]*c.lookahead_m+l[1])
        count=2 if lane=="single" else 3
        result={"valid":False,"lane":lane,"lateral_error_m":None,"heading_error_rad":None,
                "lookahead_error_m":None,"lookahead_m":c.lookahead_m,
                "confidence":0.0,"boundary_count":len(lines),"reason":"missing_or_ambiguous_boundaries"}
        candidates=[]
        for group in itertools.combinations(lines,count):
            gaps=[(r[0]-l[0])*c.lookahead_m+r[1]-l[1] for l,r in zip(group,group[1:])]
            # Allow a little apparent widening when vehicle yaw is non-zero.
            gaps=[g/math.sqrt(1+((l[0]+r[0])/2)**2) for g,l,r in zip(gaps,group,group[1:])]
            if any(abs(g-c.lane_width_m)>.075 for g in gaps): continue
            if any(abs(r[0]-l[0])>.30 for l,r in zip(group,group[1:])): continue
            l,r=group[:2] if lane!="right" else group[1:]
            slope=(l[0]+r[0])/2; b=(l[1]+r[1])/2
            score=min(g[2] for g in group)*max(0,1-max(abs(g-c.lane_width_m) for g in gaps)/.15)
            if lane=="single": score-=.3*abs(slope*c.lookahead_m+b)
            candidates.append((score,slope,b))
        candidates.sort(reverse=True)
        if candidates:
            score,slope,b=candidates[0]
            distinct=len(candidates)>1 and abs((slope*c.lookahead_m+b) -
                (candidates[1][1]*c.lookahead_m+candidates[1][2]))>.12
            if score>=.25 and not (distinct and score-candidates[1][0]<.09):
                result.update(valid=True,lateral_error_m=float(b),heading_error_rad=float(math.atan(slope)),
                              lookahead_error_m=float(slope*c.lookahead_m+b),confidence=float(min(1,score)),
                              reason="ok")
        # Visual debugging in calibrated ground coordinates.
        debug=Image.fromarray(np.where(cleaned,30,220).astype('uint8')).convert("RGB")
        draw=ImageDraw.Draw(debug)
        def px(x): return round((x+c.half_width_m)*c.ppm)
        draw.line([(px(0),0),(px(0),h-1)],fill="blue",width=2)
        for a,b,_ in lines:
            draw.line([(px(a*c.far_m+b),0),(px(a*c.near_m+b),h-1)],fill="orange",width=2)
        if result["valid"]:
            a=math.tan(result["heading_error_rad"]); b=result["lateral_error_m"]
            draw.line([(px(a*c.far_m+b),0),(px(a*c.near_m+b),h-1)],fill="green",width=3)
            p=(px(result["lookahead_error_m"]),round((c.far_m-c.lookahead_m)*c.ppm))
            draw.ellipse((p[0]-5,p[1]-5,p[0]+5,p[1]+5),fill="red")
        return result,debug
