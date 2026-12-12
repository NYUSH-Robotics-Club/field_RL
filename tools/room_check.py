"""Connect synthetic drivers to a *dedicated, empty* running room. Changes the field."""
import argparse
import asyncio
from contextlib import AsyncExitStack
import json
from pathlib import Path
from time import monotonic
from aiohttp import ClientSession, ClientTimeout


async def run(url, count, seconds, sensors=False, lidar_seats=2, hz=15., native=False):
    field={2:'ul1',6:'ul3',10:'uc'}[count]
    async with ClientSession(timeout=ClientTimeout(total=15)) as session, AsyncExitStack() as cleanup:
        async with session.get(url+'/api/status') as req:
            status=await req.json()
        if status['clients'] or not status['ok'] or status['mode']!='drive':
            raise RuntimeError('Requires an empty, available room in drive mode')
        clients=[]; names=[]; latest=[None]*count; packets=[0]*count; errors=[]
        async def reader(index,ws):
            async for raw in ws:
                message=json.loads(raw.data)
                if message['type']=='state':
                    latest[index]=message
                    packets[index]+=1
                if message['type']=='error':
                    errors.append(message["message"])
        async def until(predicate, timeout=16):
            async with asyncio.timeout(timeout):
                while not predicate():
                    if errors: raise RuntimeError(errors)
                    await asyncio.sleep(.025)
        for i in range(count):
            ws=await cleanup.enter_async_context(session.ws_connect(url+'/ws'))
            hello=await ws.receive_json()
            if hello['type']!='hello' or hello['admin']!=(i==0):
                raise RuntimeError("Unexpected seat assignment")
            names.append(hello['id'])
            clients.append(ws)
            job=asyncio.create_task(reader(i,ws))
            cleanup.callback(job.cancel)
        await until(lambda:all(latest))
        if latest[0]['field']!=field:
            await clients[0].send_json(dict(type='field',field=field))
            await until(lambda:all(m['field']==field and not m['loading'] for m in latest))
        else:
            await clients[0].send_json(dict(type='reset'))
            await asyncio.sleep(.35)
        for i,ws in enumerate(clients):
            await ws.send_json(dict(type='seat',i=i))
        await until(lambda:all([c['driver'] for c in m['cars']]==names for m in latest))
        # Alternate teams, e.g. seats 0 and 5 on a ten-vehicle UC field.
        side=count//2
        selected=[i for j in range(side) for i in (j,j+side)][:lidar_seats]
        timings={i:[] for i in selected}
        samples={i:set() for i in selected}
        sizes={i:0 for i in selected}
        readouts=[]
        endpoint=url+('/api/depth' if native else '/api/lidar')
        async def scan(index):
            deadline=begin
            while monotonic()<begin+seconds:
                sent=monotonic()
                async with session.get(endpoint,params={'seat':index}) as reply:
                    reply.raise_for_status()
                    if native:
                        cloud=json.loads(reply.headers['X-RM-Depth'])
                        good=cloud['rays']==43200 and len(await reply.read())==86400
                    else:
                        cloud=await reply.json()
                        good=cloud['rays']==1200 and len(cloud['xyz'])==cloud['count']*3
                if cloud['field']!=field or cloud['seat']!=index or not good:
                    raise ValueError('Incorrect point cloud')
                if monotonic()<begin+seconds:
                    timings[index].append(monotonic()-sent)
                    samples[index].add(cloud['seq'])
                    sizes[index]+=reply.content_length or 0
                deadline=max(deadline+1/hz,monotonic())
                await asyncio.sleep(max(0,deadline-monotonic()))
        if sensors:
            async with session.get(endpoint) as reply:
                reply.raise_for_status()
                await reply.read()
        begin=monotonic()
        if sensors:
            readouts=[asyncio.create_task(scan(i)) for i in selected]
        start=latest[0]['t']
        packet0=packets.copy()
        vmax=[0.0]*count
        while (elapsed:=monotonic()-begin)<seconds:
            for i,ws in enumerate(clients):
                await ws.send_json(dict(type='input',f=(1 if int(elapsed/.85)%2==0 else -1)))
                vmax[i]=max(vmax[i],latest[i]['cars'][i]['v'])
            await asyncio.sleep(.04)
        duration=monotonic()-begin
        t=[s['t'] for s in latest]
        rate=(t[0]-start)/duration
        spread=max(t)-min(t)
        stat=dict(field=field,vehicles=count,wall_s=round(duration,3),mean_hz=round(500*rate,1),
                  packets_per_s=[round((b-a)/duration,1) for a,b in zip(packet0,packets)],
                  last_clock_spread_s=round(spread,4),max_speed_per_vehicle=vmax,errors=errors,
                  passed=bool(min(vmax)>.1 and .94<rate<1.06 and spread<.2 and not errors))
        if sensors:
            await asyncio.gather(*readouts)
            lat=sorted(x for series in timings.values() for x in series)
            stat.update(lidar_profile='odin1', rays=43200 if native else 1200, seats=selected, requested_hz=hz,
                        lidar_hz=[round(len(x)/seconds,2) for x in timings.values()],
                        distinct_snapshot_hz=[round(len(x)/seconds,2) for x in samples.values()],
                        combined_mbit_s=round(sum(sizes.values())*8/seconds/1e6,2),
                        lidar_ms_p50=round(1000*lat[len(lat)//2],1) if lat else None,
                        lidar_ms_p95=round(1000*lat[int(len(lat)*.95)],1) if lat else None)
            stat['passed'] = stat['passed'] and all(timings.values())
        await clients[0].send_json(dict(type='reset'))
        await asyncio.sleep(.2)
        return stat


async def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--dedicated-url',required=True)
    cli.add_argument('--seconds',type=float,default=6.)
    cli.add_argument('--output',type=Path)
    cli.add_argument('--sensors', action='store_true', help='Concurrently request terrain scans per seat')
    cli.add_argument('--lidar-seats',type=int,default=2,choices=range(1,11))
    cli.add_argument('--lidar-hz',type=float,default=15.)
    cli.add_argument('--native',action='store_true',help='240 x 180 binary depth instead of JSON preview')
    args=cli.parse_args()
    if not 1<=args.lidar_hz<=15 or args.seconds<1:
        cli.error('Expected 1–15 lidar Hz and at least 1 second')
    runs=[]
    for count in (2,6,10):
        result=await run(args.dedicated_url.rstrip('/'),count,args.seconds,args.sensors,args.lidar_seats,args.lidar_hz,args.native)
        print(json.dumps(result),flush=True)
        runs.append(result)
        await asyncio.sleep(.25)
    if args.output:
        args.output.parent.mkdir(exist_ok=True,parents=True)
        args.output.write_text(json.dumps(runs,indent=2)+'\n',encoding='utf-8')
    return int(not all(r['passed'] for r in runs))


if __name__=='__main__':
    raise SystemExit(asyncio.run(main()))
