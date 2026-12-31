"""Extra buffered Field pressure run at a declared rate. Local loopback only.
The original header and payload of every recorded message are retained.
"""
import os,resource,sys
import paced_buffered as player

def main():
    rate=int(os.environ['TEST_SPEED'])
    if rate not in (1,2,4):raise ValueError('Only 1x, 2x and 4x')
    if sys.argv[sys.argv.index('--scene')+1]!='field' or sys.argv[sys.argv.index('--mode')+1]!='slam':
        raise ValueError('Use only for the Field mapping replay')
    run=player.run
    def trial(mode,exe,params,bag,out,expect,original):
        assert original==1. and mode=='slam'
        start=resource.getrusage(resource.RUSAGE_CHILDREN)
        z=run(mode,exe,params,bag,out,expect,rate)
        end=resource.getrusage(resource.RUSAGE_CHILDREN)
        z['child_cpu_user_s']=end.ru_utime-start.ru_utime
        z['child_cpu_sys_s']=end.ru_stime-start.ru_stime
        z['child_max_rss_kib']=end.ru_maxrss
        print('rate',rate,'child CPU',round(z['child_cpu_user_s']+z['child_cpu_sys_s'],3),'s',
              'peak KiB',z['child_max_rss_kib'],flush=True)
        return z
    player.run=trial
    player.main()

if __name__=='__main__':
    if not __debug__:raise SystemExit('Enable checks')
    main()
