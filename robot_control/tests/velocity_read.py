# If I want to read the velocity
# I have to rewrite the get_observation(self) function in so101_follower.py\
# Subclass the so101_follower class
# replace the function get_observation(self) function in so101_follower.py
# pos_dict = self.buf.sync_read("Present_Position") => format (how they did)
# vel_dict = self.buf.sync_read("Present_Velocity") => format 
# obs_dict = pos_dict | vel_dict (MAKE SURE THIS OPERATOR WORKS IN REPL)

# return => use for testing policy
