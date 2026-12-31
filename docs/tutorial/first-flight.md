# First Flight ✈️

## Mock Drones Flight - explanatory

So You want your drones to fly as fast and easily as You can, huh? Not so fast! Before we dive
into the world of real Bitcraze drones, we will polish our understanding of the API using
mock drones. "Huh?!", You will say, "why do I have to learn using mocks when I could just
straight up make my drones fly? This is so boring!" We understand where this reasoning comes
 from, but for real, hear us out. Mocks are perfect for building out Your intuition about the API
and what Your code actually does. Before You jump and start piloting drones with a vibe-coded
app that You have no understanding of, You should definitely bet on building theoretic foundations for
Yourself. This ain't some toy, this is physical hardware. You could harm Your surroundings, drones themself 
and even other people if You are not cautious! That's why we recommend readding this guide thoroughly before
You make your precious drones fly.

```python title="first_flight.py"
--8<-- "docs_src/first_flight.py"
```

As You can see, the code is simple, so there won't be much learning, so stay with me for few minutes.

First, we begin with creating a **Factory** which will automatically create all library-specific assers for us.
Here, we are not using any real drone library such as Cflib, so the ```MockFactory``` is purely for demonstration purposes.
Nevertheless, it behaves exactly the same as the real ones. 

```python
--8<-- "docs_src/first_flight.py:3:4"
```

Okay, maybe not entirely the same as the real ones. On line 4-th, we have to comply with the fact this factory is, in fact,
a mock, so we add a drone to it. We have to do this in the example, because there is no real way of "scanning" for mock
drones. Like what would they use? Bluetooth? Any other fancy wireless protocol? No, because they don't exist, of course.
This is a way of telling out mock scanner what drones we would like it to find for use. This is the only line that diverges
from the API usage with physical drones. We will come back to it later when we introduce an example with physical drones using Cflib.

```python
--8<-- "docs_src/first_flight.py:6:9"
```

Here is where the real fun begins! We start with introduction of the ```SwarmSDK``` class which acts like a coordinator
of drones. It helps us manage connections with drones: using ```connect()``` and ```connect_swarm()``` methods we can
establish connection with a single or multiple drones that later on, we can take control of. Similarly, we can use this
class's methods to close out connection to drones utilising ```close()``` method which closes all established connections.

## Bitcraze Drones Flight
