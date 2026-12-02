"""Small deterministic ROS stand-in for testing the actual delivery node code.

This runs callbacks, action coroutines, timers, and service replies on a virtual
clock. It exercises control flow without DDS, ROS-generated Python types, or a bot.
"""

import heapq
import inspect
import itertools
import sys
import types


class Future:
    def __init__(self):
        self.complete = False
        self.value = None
        self.error = None
        self.callbacks = []

    def done(self):
        return self.complete

    def result(self):
        if self.error:
            raise self.error
        return self.value

    def set_result(self, value):
        self.value = value
        self.finish()

    def set_exception(self, error):
        self.error = error
        self.finish()

    def finish(self):
        if self.complete:
            raise RuntimeError('Future completed twice')
        self.complete = True
        for callback in self.callbacks:
            world.later(0, lambda cb=callback: cb(self))

    def cancel(self):
        self.set_exception(RuntimeError('Future canceled'))

    def add_done_callback(self, callback):
        if self.complete:
            world.later(0, lambda: callback(self))
        else:
            self.callbacks.append(callback)

    def __await__(self):
        while not self.complete:
            yield self
        return self.result()


class Task(Future):
    def __init__(self, coroutine):
        super().__init__()
        self.coroutine = coroutine
        world.later(0, self.step)

    def step(self, _future=None):
        try:
            waiting = self.coroutine.send(None)
            waiting.add_done_callback(self.step)
        except StopIteration as stop:
            self.set_result(stop.value)
        except Exception as error:
            self.set_exception(error)


class World:
    def __init__(self):
        self.now = 0.0
        self.events = []
        self.ids = itertools.count()
        self.subscribers = {}
        self.services = {}
        self.actions = {}
        self.parameters = {}
        self.published = []
        self.logs = []

    def monotonic(self):
        return self.now

    def later(self, seconds, callback):
        heapq.heappush(self.events, (self.now + seconds, next(self.ids), callback))

    def run_until(self, predicate, timeout=300):
        deadline = self.now + timeout
        while not predicate():
            if not self.events or self.events[0][0] > deadline:
                self.now = deadline
                raise AssertionError('Virtual-time deadline expired')
            self.now, _event_id, callback = heapq.heappop(self.events)
            callback()


world = World()


def reset():
    global world
    world = World()
    return world


class Message:
    fields = {}

    def __init__(self, **values):
        for key, factory in self.fields.items():
            setattr(self, key, factory())
        self.__dict__.update(values)


def message(name, **fields):
    return type(name, (Message,), {'fields': fields})


Point = message('Point', x=float, y=float, z=float)
Pose = message('Pose', position=Point, orientation=lambda: types.SimpleNamespace(x=0., y=0., z=0., w=0.))
PoseStamped = message('PoseStamped', pose=Pose, header=lambda: types.SimpleNamespace(frame_id='', stamp=None))
ForwardPos = message('ForwardPos', ids=list, pulses=list, duration=float)
InversePos = message('InversePos', x=float, y=float, z=float, roll=float, pitch=float, duration=float, pulse=int)
Gripper = message('Gripper', pulse=int, duration=float)
BusServoState = message('BusServoState', present_id=list, position=list, stop=list)
SetBusServoState = message('SetBusServoState', state=list, duration=float)
GetBusServoCmd = message('GetBusServoCmd', id=int, get_position=int)
GetBusServoState = type('GetBusServoState', (), {
    'Request': message('Request', cmd=list),
    'Response': message('Response', success=bool, state=list)})
GetAngles = type('GetAngles', (), {
    'Request': message('Request'), 'Response': message('Response', ids=list, pulses=list)})
Trigger = type('Trigger', (), {
    'Request': message('Request'), 'Response': message('Response', success=bool, message=str)})
Pick = type('Pick', (), {
    'Goal': message('Goal', target=Point),
    'Result': message('Result', success=bool, message=str),
    'Feedback': message('Feedback', stage=str)})
Place = type('Place', (), {
    'Goal': message('Goal', target=Point),
    'Result': message('Result', success=bool, message=str),
    'Feedback': message('Feedback', stage=str)})
NavigateToPose = type('NavigateToPose', (), {
    'Goal': message('Goal', pose=PoseStamped, behavior_tree=str),
    'Result': message('Result'), 'Feedback': message('Feedback', distance_remaining=float)})


class ParameterUninitializedException(Exception):
    pass


DOUBLE_ARRAY = object()


class Publisher:
    def __init__(self, topic):
        self.topic = topic

    def get_subscription_count(self):
        return len(world.subscribers.get(self.topic, []))

    def publish(self, value):
        world.published.append((world.now, self.topic, value))
        for callback in world.subscribers.get(self.topic, []):
            world.later(0.001, lambda cb=callback: cb(value))


class Timer:
    def __init__(self, period, callback):
        self.period = period
        self.callback = callback
        self.canceled = False
        world.later(period, self.fire)

    def fire(self):
        if not self.canceled:
            self.callback()
            world.later(self.period, self.fire)


class ServiceClient:
    def __init__(self, service):
        self.service = service

    def service_is_ready(self):
        return self.service in world.services

    def call_async(self, request):
        future = Future()
        service_type, callback = world.services[self.service]

        def invoke():
            try:
                result = callback(request, service_type.Response())
                if inspect.isawaitable(result):
                    task = Task(result)
                    task.add_done_callback(finish_task)
                elif not future.done():
                    future.set_result(result)
            except Exception as error:
                if not future.done():
                    future.set_exception(error)

        def finish_task(task):
            if not future.done():
                try:
                    future.set_result(task.result())
                except Exception as error:
                    future.set_exception(error)

        world.later(0.001, invoke)
        return future


class Node:
    def __init__(self, name):
        self.name = name
        self.params = {}

    def declare_parameter(self, name, value):
        self.params[name] = world.parameters.get(self.name, {}).get(name, value)

    def get_parameter(self, name):
        if self.params[name] is DOUBLE_ARRAY:
            raise ParameterUninitializedException(name)
        return types.SimpleNamespace(value=self.params[name])

    def create_publisher(self, _type, topic, _qos):
        return Publisher(topic)

    def create_subscription(self, _type, topic, callback, _qos):
        world.subscribers.setdefault(topic, []).append(callback)
        return callback

    def create_service(self, service_type, service, callback, **_kwargs):
        world.services[service] = (service_type, callback)
        return callback

    def create_client(self, _type, service, **_kwargs):
        return ServiceClient(service)

    def create_timer(self, period, callback):
        return Timer(period, callback)

    def destroy_timer(self, timer):
        timer.canceled = True

    def get_logger(self):
        def log(value, **_kwargs):
            world.logs.append((world.now, self.name, value))
        return types.SimpleNamespace(info=log, warn=log, error=log)

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: world.now))


GoalResponse = types.SimpleNamespace(ACCEPT=1, REJECT=2)
CancelResponse = types.SimpleNamespace(ACCEPT=1, REJECT=2)


class ActionServer:
    def __init__(self, _node, action_type, name, execute, **kwargs):
        self.action_type = action_type
        self.execute = execute
        self.accept = kwargs.get('goal_callback', lambda req: GoalResponse.ACCEPT)
        self.cancel = kwargs.get('cancel_callback', lambda handle: CancelResponse.ACCEPT)
        self.requests = []
        self.handles = []
        world.actions[name] = self


class GoalHandle:
    def __init__(self, server, request, feedback_callback):
        self.server = server
        self.request = request
        self.accepted = True
        self.is_cancel_requested = False
        self.status = 2
        self.feedback_callback = feedback_callback
        self.completed = Future()
        self.cancel_requests = 0

    def get_result_async(self):
        return self.completed

    def cancel_goal_async(self):
        self.cancel_requests += 1
        future = Future()
        if self.server.cancel(self) == CancelResponse.ACCEPT:
            self.is_cancel_requested = True
        future.set_result(types.SimpleNamespace(return_code=0))
        return future

    def publish_feedback(self, feedback):
        if self.feedback_callback:
            self.feedback_callback(types.SimpleNamespace(feedback=feedback))

    def succeed(self):
        self.status = 4

    def canceled(self):
        self.status = 5

    def abort(self):
        self.status = 6


class ActionClient:
    def __init__(self, _node, action_type, name):
        self.name = name
        self.action_type = action_type
        self.response_delay = 0.01

    def server_is_ready(self):
        return self.name in world.actions

    def send_goal_async(self, request, feedback_callback=None):
        future = Future()
        server = world.actions[self.name]
        if not isinstance(request, server.action_type.Goal):
            raise TypeError('Action type mismatch')
        server.requests.append((world.now, request))

        def accept():
            if server.accept(request) != GoalResponse.ACCEPT:
                future.set_result(types.SimpleNamespace(accepted=False))
                return
            handle = GoalHandle(server, request, feedback_callback)
            server.handles.append(handle)
            future.set_result(handle)
            task = Task(server.execute(handle))

            def finished(result_task):
                result = result_task.result()
                handle.completed.set_result(types.SimpleNamespace(status=handle.status, result=result))
            task.add_done_callback(finished)

        world.later(self.response_delay, accept)
        return future


def install():
    def module(name, **attrs):
        result = types.ModuleType(name)
        result.__dict__.update(attrs)
        sys.modules[name] = result

    module('rclpy', ok=lambda: True)
    module('rclpy.node', Node=Node)
    module('rclpy.task', Future=Future)
    module('rclpy.parameter', Parameter=types.SimpleNamespace(Type=types.SimpleNamespace(DOUBLE_ARRAY=DOUBLE_ARRAY)))
    module('rclpy.exceptions', ParameterUninitializedException=ParameterUninitializedException)
    module('rclpy.signals', SignalHandlerOptions=types.SimpleNamespace(NO=0))
    module('rclpy.callback_groups', ReentrantCallbackGroup=object)
    module('rclpy.action', ActionClient=ActionClient, ActionServer=ActionServer,
           GoalResponse=GoalResponse, CancelResponse=CancelResponse)
    module('tutorial_interfaces')
    module('tutorial_interfaces.msg', ForwardPos=ForwardPos, Gripper=Gripper, InversePos=InversePos)
    module('tutorial_interfaces.srv', GetAngles=GetAngles)
    module('tutorial_interfaces.action', Pick=Pick, Place=Place)
    module('ros_robot_controller_msgs')
    module('ros_robot_controller_msgs.msg', BusServoState=BusServoState,
           GetBusServoCmd=GetBusServoCmd, SetBusServoState=SetBusServoState)
    module('ros_robot_controller_msgs.srv', GetBusServoState=GetBusServoState)
    module('std_srvs')
    module('std_srvs.srv', Trigger=Trigger)
    module('nav2_msgs')
    module('nav2_msgs.action', NavigateToPose=NavigateToPose)
    module('action_msgs')
    module('action_msgs.msg', GoalStatus=types.SimpleNamespace(STATUS_SUCCEEDED=4))
