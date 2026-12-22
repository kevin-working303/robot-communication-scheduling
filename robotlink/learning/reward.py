"""On-time outcomes, including event-triggered task chains, with no lookahead."""
def utility(r,c,n):
    def ratio(a,b):
        return r.get(a,0)/r[b] if r.get(b) else 0.
    def misses(kind):
        return r.get(kind+'_due',0)-r.get(kind+'_ok',0)
    def weight(kind):
        p=c['priority']
        return p['levels'][p['traffic'][kind]]['weight']/p['levels']['P1']['weight']
    def signed(kind):
        return r.get(kind+'_ok',0)-misses(kind)
    # A missing service generates no reward or penalty for this window.
    terms={
        'video':weight('video')*ratio('video_timely','video_parts'),
        'image':weight('image')*signed('image'),
        'progress':weight('image')*r.get('image_progress',0),
        'sensor':weight('sensor')*ratio('sensor_fresh','sensor_pairs'),
        'position':weight('position')*.5*(ratio('position_fresh','position_pairs')+r.get('position_full',0)),
        'management':-weight('management')*misses('management')/(2*n),
        'alert':-sum(weight(k)*misses(k) for k in ('person','obstacle')),
        'task':-sum(weight(k)*misses(k) for k in ('can','claim','complete')),
        'coordination':signed('coord'),
        'ap_tx':-r['ap_tx'],'busy':-r['busy'],
        'backlog':-weight('image')*r.get('pressure',0),'association':r['associated']-1
    }
    return sum(c['reward'][k]*v for k,v in terms.items())
