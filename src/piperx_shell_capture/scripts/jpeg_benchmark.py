#!/usr/bin/env python3
"""Compare quality/size on existing frames; never modify source recordings."""
import argparse,bisect,json,time,hashlib,io
from pathlib import Path
import numpy as np
import cv2
from PIL import Image,JpegImagePlugin
from piperx_shell_capture.annotations import load_episode_metadata,frame_index
from piperx_shell_capture.annotation_gui import BagImages
from piperx_shell_capture.image_codec import encode_rgb


def ssim(a,b):
    # Standard local grayscale SSIM, 11x11 Gaussian, sigma 1.5, uint8 range 255.
    a=cv2.cvtColor(a,cv2.COLOR_RGB2GRAY).astype(np.float64)
    b=cv2.cvtColor(b,cv2.COLOR_RGB2GRAY).astype(np.float64)
    ua=cv2.GaussianBlur(a,(11,11),1.5);ub=cv2.GaussianBlur(b,(11,11),1.5)
    va=cv2.GaussianBlur(a*a,(11,11),1.5)-ua*ua;vb=cv2.GaussianBlur(b*b,(11,11),1.5)-ub*ub
    cov=cv2.GaussianBlur(a*b,(11,11),1.5)-ua*ub
    score=((2*ua*ub+6.5025)*(2*cov+58.5225))/((ua*ua+ub*ub+6.5025)*(va+vb+58.5225))
    return float(score[5:-5,5:-5].mean())


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('episodes',nargs='+');p.add_argument('--output',required=True)
    p.add_argument('--per-view',type=int,default=24);args=p.parse_args();out=Path(args.output);out.mkdir(parents=True,exist_ok=False)
    results={q:[] for q in [90,95,97]};sources=[];examples=[]
    for episode in args.episodes:
        episode=Path(episode).expanduser();meta=load_episode_metadata(episode);frames=frame_index(episode);reader=BagImages(episode,meta['config'])
        ev={e['event']:e['monotonic_ns'] for e in meta['events']}
        sources.append(dict(episode=episode.name,annotation_revision=meta.get('annotation_revision'),source_manifest_sha256=hashlib.sha256((episode/'checksums.json').read_bytes()).hexdigest()))
        for key,rows in frames.items():
            selected=set(np.linspace(0,len(rows)-1,args.per_view,dtype=int).tolist())
            times=[r['receive_monotonic_ns'] for r in rows]
            for event in ['cue_start','choices_ready','first_contact','task_complete']:
                if event in ev:selected.add(max(0,min(len(rows)-1,bisect.bisect_left(times,ev[event]))))
            for index in sorted(selected):
                rgb=reader.image(rows[index]);raw=rgb.nbytes
                for quality in results:
                    start=time.perf_counter();jpg=encode_rgb(rgb,quality);elapsed=(time.perf_counter()-start)*1000
                    assert JpegImagePlugin.get_sampling(Image.open(io.BytesIO(jpg)))==0
                    decoded=cv2.cvtColor(cv2.imdecode(np.frombuffer(jpg,dtype=np.uint8),cv2.IMREAD_COLOR),cv2.COLOR_BGR2RGB)
                    mse=float(np.mean((rgb.astype(np.float32)-decoded.astype(np.float32))**2))
                    psnr=float(10*np.log10(255**2/max(mse,1e-12)))
                    results[quality].append(dict(episode=episode.name,view=key,frame_index=index,
                        raw_bytes=raw,jpeg_bytes=len(jpg),encode_ms=elapsed,psnr_db=psnr,ssim=ssim(rgb,decoded)))
                if key=='fixed_rgb' and ev.get('first_contact') and index==max(0,min(len(rows)-1,bisect.bisect_left(times,ev['first_contact']))):
                    decoded=np.asarray(Image.open(io.BytesIO(encode_rgb(rgb,95))).convert('RGB'))
                    cv2.imwrite(str(out/(episode.name+'_contact_original.png')),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR))
                    cv2.imwrite(str(out/(episode.name+'_contact_jpeg95.png')),cv2.cvtColor(decoded,cv2.COLOR_RGB2BGR))
                    strip=np.hstack([rgb,decoded]);cv2.imwrite(str(out/(episode.name+'_contact_comparison.png')),cv2.cvtColor(strip,cv2.COLOR_RGB2BGR))
                    examples.append(episode.name+'_contact_comparison.png')
        reader.close()
    summary={}
    for quality,rows in results.items():
        raw=sum(r['raw_bytes'] for r in rows);encoded=sum(r['jpeg_bytes'] for r in rows)
        summary[quality]=dict(frames=len(rows),raw_bytes=raw,jpeg_bytes=encoded,size_ratio=encoded/raw,
            reduction_factor=raw/encoded,encode_ms_mean=float(np.mean([r['encode_ms'] for r in rows])),
            encode_ms_p95=float(np.percentile([r['encode_ms'] for r in rows],95)),
            psnr_mean_db=float(np.mean([r['psnr_db'] for r in rows])),psnr_min_db=min(r['psnr_db'] for r in rows),
            ssim_mean=float(np.mean([r['ssim'] for r in rows])),ssim_min=min(r['ssim'] for r in rows))
    report=dict(sources=sources,quality_results=summary,chroma_subsampling='444',examples=examples,
                note='JPEG is lossy; measurements cover sampled real frames, not the entire recording.')
    (out/'benchmark.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    (out/'frame_metrics.json').write_text(json.dumps(results,indent=2)+'\n');print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
