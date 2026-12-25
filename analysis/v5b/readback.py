"""Bounded attempts on one persistent, read-only parameter client."""
import time

def verify_values(client,request,spin,convert,expected,record,save):
    for attempt in range(1,5):
        start=time.monotonic()
        future=client.call_async(request)
        spin(future)
        done=future.done()
        reply=future.result() if done else None
        def log(result):
            record(dict(attempt=attempt,elapsed_s=time.monotonic()-start,result=result))
        if reply is None:
            if not done:
                client.remove_pending_request(future)
            log('NO_RESPONSE' if done else 'TIMEOUT')
            continue
        actual=dict(zip(expected,map(convert,reply.values)))
        save('controller.json',dict(expected=expected,actual=actual))
        if len(reply.values)!=len(expected) or actual!=expected:
            log('MISMATCH')
            raise ValueError('CONTROLLER_MISMATCH')
        log('PASS')
        return
    raise TimeoutError('CONTROLLER_READ_TIMEOUT')
