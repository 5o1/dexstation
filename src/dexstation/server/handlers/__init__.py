"""HTTP route families for the collection server.

Handlers read legacy module helpers through server.app so its patch points remain
active after extraction. Shared application state lives in handlers.state.
"""
